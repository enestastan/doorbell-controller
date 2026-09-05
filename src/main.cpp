#include <Arduino.h>
#include <ArduinoOTA.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <PubSubClient.h>

/* ── pin definitions ──────────────────────────────────────────────────────── */
/* GPIO1=TX and GPIO3=RX are the RS-485 UART (Arduino Serial).               */
#define PIN_RS485_DE   12 /* D6 → MAX485 DE + /RE                    */
#define PIN_I2C_SDA    4  /* D2 → ATA2508 SDA                        */
#define PIN_I2C_SCL    5  /* D1 → ATA2508 SCL                        */
#define PIN_TOUCH_NRST 14 /* D5 → ATA2508 NRST (active low, open-drain) */

/* ── NA-DE V-BUS7 protocol constants ──────────────────────────────────────── */
#define MY_ADDR      0x10
#define CENTRAL_ADDR 0xFE
#define CENTRAL_A    0x01 /* building door */
#define CENTRAL_B    0x02 /* garden door   */

#define CMD_PING_REQ   0xE1
#define CMD_PING_REPLY 0xE2
#define CMD_RING       0xB0
#define CMD_OPEN       0x92

#define EEPROM_RESET_ADDR 0 /* uint32_t reset counter at byte 0 */

/* ── ATA2508 capacitive touch controller (I2C slave impersonation) ────────── */
/* The intercom MCU polls the ATA2508 over I2C: it writes a register address
   (0x75 = buttons 1-4, 0x76 = buttons 5-8), issues a STOP, then reads one byte
   holding the pressed-button bitmask.  The OPEN button is bit 1 of 0x75; the
   idle answer is 0x00.  To inject a press we hold the real controller in reset
   so it lets go of the bus, and answer one 0x75 read ourselves. */
#define TOUCH_I2C_ADDR   0x58 /* 7-bit address of the ATA2508            */
#define TOUCH_REG_BTN_LO 0x75 /* buttons 1-4 bitmask register            */
#define TOUCH_BTN_OPEN   0x02 /* OPEN button bit within TOUCH_REG_BTN_LO */
#define OPEN_TIMEOUT_MS  1000 /* ~3 poll cycles at the observed 268 ms   */

/* Bus-level shorthands.  We only ever pull SDA low or let it float; SCL is
   never driven, so we never stretch the clock. */
#define SDA_BIT (1 << PIN_I2C_SDA)
#define SCL_BIT (1 << PIN_I2C_SCL)

#define SDA_PULL_LOW() (GPES = SDA_BIT) /* enable output; the latch holds 0 */
#define SDA_RELEASE()  (GPEC = SDA_BIT) /* back to input; bus pull-up wins  */

/* Hang guard for an edge wait, roughly 100 us at either CPU clock.  Counted in
   loop iterations rather than ccount() reads: polling the cycle counter every
   spin would double how long it takes us to notice an edge, and the master only
   gives us ~5 us of SCL low to put the next bit on the bus. */
#define I2C_EDGE_TIMEOUT_SPINS ((F_CPU / 1000000UL) * 20UL)

/* ── WiFi / MQTT configuration (values injected from secrets.ini) ─────────── */
#ifndef WIFI_SSID
#error "WIFI_SSID not defined — copy secrets.ini.example to secrets.ini"
#endif
#ifndef WIFI_PASS
#error "WIFI_PASS not defined — copy secrets.ini.example to secrets.ini"
#endif
#ifndef MQTT_HOST
#error "MQTT_HOST not defined — copy secrets.ini.example to secrets.ini"
#endif
#ifndef OTA_PASS
#error "OTA_PASS not defined — copy secrets.ini.example to secrets.ini"
#endif

static const char *s_wifi_ssid = WIFI_SSID;
static const char *s_wifi_pass = WIFI_PASS;
/* MQTT_HOST may be a literal IP or an mDNS name (e.g. "mydevice" / "mydevice.local") */
static const char *s_mqtt_host = MQTT_HOST;
/* password espota.py must present before we accept a firmware image */
static const char *s_ota_pass = OTA_PASS;
static const int MQTT_PORT = 1883;
static const char *MQTT_ID = "intercom";

static const char *TOPIC_OPEN = "intercom/open";
static const char *TOPIC_HISTORY = "intercom/history";
static const char *TOPIC_MODE = "intercom/mode";
static const char *TOPIC_RESET = "intercom/reset";

static const char *TOPIC_RING = "intercom/ring";
static const char *TOPIC_STATUS = "intercom/status";

/* ── Configuration ─────────────────────────────────────────── */

#define RING_CAPACITY 16 /* must be a power of 2 for fast modulo */
#define FRAME_MAX     8  /* max payload bytes any command can request */
typedef struct
{
    uint8_t buf[RING_CAPACITY];
    uint32_t head;  /* index of the latest written byte     */
    uint32_t count; /* how many valid bytes are stored      */
} RingBuf;

typedef enum
{
    SM_IDLE,     /* waiting for any byte                    */
    SM_DISPATCH, /* examine latest byte, decide what to do  */
    SM_WAIT_N,   /* collecting n more bytes                 */
    SM_PROCESS,  /* full frame ready — call handler         */
} SmState;

typedef struct
{
    SmState state;
    uint8_t cmd;              /* command byte that started the frame  */
    uint8_t frame[FRAME_MAX]; /* assembled payload (oldest first)     */
    uint8_t need;             /* bytes still expected                 */
    uint8_t collected;        /* bytes collected so far               */
} StateMachine;

static inline bool ring_peek (const RingBuf *rb, uint32_t i, uint8_t *out);


/* ── runtime state ────────────────────────────────────────────────────────── */
static RingBuf rb;
static StateMachine sm;
static WiFiClient s_wifi;
static PubSubClient s_mqtt(s_wifi);

static volatile bool s_open_req = false;
static volatile bool s_history_req = false;
static volatile bool s_mode_all = false;
static volatile bool s_reset_req = false;
static bool s_ota_active = false;
static uint8_t s_cmd_remaining = 0;
static bool s_is_cmd_ring = false;

/* register the master last selected, carried between transactions */
static uint8_t s_touch_reg = 0;

struct __attribute__((packed)) Message
{
    uint8_t cmd;  /* 0xE1 */
    uint8_t zero; /* 0x00 */
    uint8_t addr; /* 0x00..0x10, 0xFE */
    uint8_t one;  /* 0x01 */
    uint8_t footer;
};
_Static_assert(sizeof(Message) == 5, "Message struct must be exactly 5 bytes long");

static Message PING_REQ = {CMD_PING_REQ, 0x00, MY_ADDR, 0x01, 0x00};
static Message PING_REPLY_MON = {CMD_PING_REPLY, 0x00, MY_ADDR, 0x01, 0x02};
static Message PING_REPLY_BUILDING = {CMD_PING_REPLY, 0x00, CENTRAL_ADDR, CENTRAL_A, 0x05};
static Message PING_REPLY_GARDEN = {CMD_PING_REPLY, 0x00, CENTRAL_ADDR, CENTRAL_B, 0x05};
static Message OPEN_REPLY_MON = {CMD_OPEN, 0x00, MY_ADDR, 0x01, 0x00};
static Message RING_REQ_BUILDING = {CMD_PING_REQ, 0x00, CENTRAL_ADDR, CENTRAL_A, 0x00};
static Message RING_REQ_GARDEN = {CMD_PING_REQ, 0x00, CENTRAL_ADDR, CENTRAL_B, 0x00};
static Message RING_REPLY = {CMD_RING, 0x00, MY_ADDR, 0xFF, 0x00};

/* ── Command table ─────────────────────────────────────────── */

/*
 * Map a command byte → how many additional bytes to collect.
 * Return 0  for single-byte commands (no payload).
 * Return -1 for unknown / ignored bytes.
 */
static int8_t cmd_payload_len (uint8_t cmd)
{
    switch (cmd)
    {
    case CMD_RING:
    case CMD_OPEN:
        return 1; /* skip 00 and wait for addr byte */
    default:
        return -1; /* unknown — stay idle            */
    }
}

/*
 * Called from your frame-handler — implement per command.
 */
static void sm_handle_frame (uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    char message[48] = {0};
    char door[16] = "unknown";
    uint8_t byte = 0;

    if (s_history_req)
    {
        s_history_req = false;
        snprintf(message, sizeof(message), "buffer:");
        for (uint8_t i = 0; i < RING_CAPACITY; i++)
        {
            char b[4];
            if (!ring_peek(&rb, i, &byte))
            {
                byte = 0xFF;
            }
            snprintf(b, sizeof(b), "%02X ", byte);
            strncat(message, b, sizeof(message) - strlen(message) - 1);
        }
        s_mqtt.publish(TOPIC_STATUS, message);
    }

    if (!s_mode_all && payload[0] != MY_ADDR)
    {
        return;
    }

    if (CMD_RING == cmd)
    {
        if (ring_peek(&rb, 3, &byte))
        {
            if (byte == CENTRAL_A)
            {
                strncpy(door, "building", sizeof(door) - 1);
            }
            else if (byte == CENTRAL_B)
            {
                strncpy(door, "garden", sizeof(door) - 1);
            }
        }
        snprintf(message, sizeof(message), "{\"door\":\"%s\", \"addr\": %d}", door, payload[0]);
        s_mqtt.publish(TOPIC_RING, message);
    }
    else if (CMD_OPEN == cmd)
    {
        snprintf(message, sizeof(message), "open pressed for addr: %d", payload[0]);
        s_mqtt.publish(TOPIC_STATUS, message);
    }
    else
    {
        snprintf(message, sizeof(message), "unknown command: %02X", cmd);
        s_mqtt.publish(TOPIC_STATUS, message);
    }
}


/* ── Ring buffer ───────────────────────────────────────────── */

/* Initialize / reset */
static inline void ring_init (RingBuf *rb)
{
    memset(rb, 0, sizeof(*rb));
}

/* Write one byte (overwrites oldest when full — sliding window) */
static inline void ring_push (RingBuf *rb, uint8_t byte)
{
    rb->head = (rb->head + 1) & (RING_CAPACITY - 1);
    rb->buf[rb->head] = byte;
    if (rb->count < RING_CAPACITY)
        rb->count++;
}

/*
 * Read byte at logical offset i from the latest:
 *   i=0 → latest byte (head)
 *   i=1 → one before, etc.
 * Returns false if i is out of the valid window.
 */
static inline bool ring_peek (const RingBuf *rb, uint32_t i, uint8_t *out)
{
    if (i >= rb->count)
        return false;
    *out = rb->buf[(rb->head - i + RING_CAPACITY) & (RING_CAPACITY - 1)];
    return true;
}


/* ── State machine ─────────────────────────────────────────── */


static inline void sm_init (StateMachine *sm)
{
    memset(sm, 0, sizeof(*sm));
    sm->state = SM_IDLE;
}


/*
 * Drive the state machine with one new byte.
 * Call this every time ring_push() is called.
 */
void sm_process_byte (StateMachine *sm, const RingBuf *rb)
{
    uint8_t latest;

    switch (sm->state)
    {
    case SM_IDLE:
        /* fall straight through to DISPATCH on every new byte */
        sm->state = SM_DISPATCH;
        /* FALLTHROUGH */

    case SM_DISPATCH:
    {
        if (!ring_peek(rb, 0, &latest))
            break;

        int8_t n = cmd_payload_len(latest);
        if (n < 0)
        {
            /* unknown byte — stay / return to idle */
            sm->state = SM_IDLE;
            break;
        }
        sm->cmd = latest;
        sm->collected = 0;
        sm->need = (uint8_t)n;

        if (sm->need == 0)
        {
            sm->state = SM_PROCESS; /* zero-payload: handle immediately */
        }
        else
        {
            sm->state = SM_WAIT_N;
        }
        break;
    }

    case SM_WAIT_N:
    {
        /*
             * A new byte just arrived (it's already in the ring).
             * Collect into frame[], oldest first:
             *   the byte at offset `need - collected` is what we want next
             *   (because latest byte is offset 0, the one before is offset 1, …)
             */
        uint8_t byte;

        /* pull the newly arrived byte into the payload frame */
        if (!ring_peek(rb, 0, &byte))
            break;

        sm->frame[sm->collected++] = byte;

        if (sm->collected >= sm->need)
        {
            sm->state = SM_PROCESS;
        }
        break;
    }

    case SM_PROCESS:
        sm_handle_frame(sm->cmd, sm->frame, sm->collected);
        sm_init(sm); /* reset — ready for next frame */
        sm->state = SM_IDLE;
        break;
    }
}

/* ── Public API ────────────────────────────────────────────── */

/*
 * Call this from your UART ISR or read loop.
 */
void serial_receive_byte (RingBuf *rb, StateMachine *sm, uint8_t byte)
{
    if (byte == 0x00)
    {
        return;
    }
    ring_push(rb, byte);
    sm_process_byte(sm, rb);
}

/* ── ATA2508 impersonation: polled I2C slave ──────────────────────────────── */
/*
 * The ESP8266 has no I2C slave peripheral, and the core's software slave
 * reconstructs the bus from GPIO edge interrupts — roughly 2-4 us of interrupt
 * entry and dispatch against a 5 us half-period at 100 kHz, with WiFi ISRs
 * preempting on top.  One missed SCL edge desyncs the bit counter and the
 * address never matches, which is what it did here.
 *
 * We hold NRST low and block for the whole open window anyway, so there is
 * nothing else for the CPU to do: poll the lines instead.  A GPI read is a few
 * cycles against a 10 us bit period, and the transaction runs with interrupts
 * off so nothing can preempt us mid-byte.  Everything on this path is IRAM_ATTR
 * so a flash cache miss cannot stall us either.
 */

/* Spin until SCL reaches `level`.  False on timeout — the caller abandons the
   transaction and picks up the next poll cycle. */
static bool IRAM_ATTR i2c_wait_scl (bool level)
{
    uint32_t want = level ? SCL_BIT : 0;
    uint32_t spins = I2C_EDGE_TIMEOUT_SPINS;

    while ((GPI & SCL_BIT) != want)
    {
        if (--spins == 0)
            return false;
    }
    return true;
}

/* Sample 8 bits MSB-first on SCL rising edges.  Enters and leaves with SCL low. */
static bool IRAM_ATTR i2c_read_byte (uint8_t *out)
{
    uint8_t v = 0;

    for (uint8_t i = 0; i < 8; i++)
    {
        if (!i2c_wait_scl(true))
            return false;
        v = (uint8_t)((v << 1) | ((GPI & SDA_BIT) ? 1 : 0));
        if (!i2c_wait_scl(false))
            return false;
    }
    *out = v;
    return true;
}

/* Pull SDA low for one clock to ACK.  Entered with SCL low. */
static bool IRAM_ATTR i2c_send_ack (void)
{
    bool ok;

    SDA_PULL_LOW();
    ok = i2c_wait_scl(true) && i2c_wait_scl(false);
    SDA_RELEASE();
    return ok;
}

/*
 * ACK the address byte and immediately shift out `v`, MSB first.  These are one
 * function on purpose.  Previously the ACK helper ended with SDA_RELEASE() and
 * the caller then computed the value and called a separate writer; that cost
 * ~6 us against a ~5 us SCL low period, so bit 7 reached the bus after the
 * master had already sampled it and it read 0x82 instead of 0x02.  Here nothing
 * happens between the ACK clock falling and bit 7 being driven — and since bit 7
 * of every answer we send is 0, SDA simply stays low from the ACK.
 */
static bool IRAM_ATTR i2c_ack_and_send (uint8_t v)
{
    SDA_PULL_LOW(); /* ACK the address */
    if (!i2c_wait_scl(true) || !i2c_wait_scl(false))
    {
        SDA_RELEASE();
        return false;
    }

    for (uint8_t i = 0; i < 8; i++)
    {
        if (v & 0x80)
            SDA_RELEASE();
        else
            SDA_PULL_LOW();
        v = (uint8_t)(v << 1);

        if (!i2c_wait_scl(true) || !i2c_wait_scl(false))
        {
            SDA_RELEASE();
            return false;
        }
    }

    SDA_RELEASE(); /* let the master clock its ACK/NACK */
    return i2c_wait_scl(true) && i2c_wait_scl(false);
}

/*
 * Handle one transaction, entered immediately after a START with SCL still
 * high.  Returns true if we just served a read of TOUCH_REG_BTN_LO, i.e. the
 * master has taken the OPEN press.  Runs with interrupts disabled.
 */
static bool IRAM_ATTR i2c_transaction (void)
{
    uint8_t addr, reg;

    if (!i2c_wait_scl(false)) /* end of the START condition */
        return false;
    if (!i2c_read_byte(&addr))
        return false;
    if ((addr & 0xFE) != (TOUCH_I2C_ADDR << 1))
        return false; /* not for us */
    if (addr & 0x01)  /* read: answer for the register selected last time */
    {
        /* worked out before the ACK so the critical path carries no arithmetic */
        uint8_t value = (s_touch_reg == TOUCH_REG_BTN_LO) ? TOUCH_BTN_OPEN : 0x00;

        if (!i2c_ack_and_send(value))
            return false;
        return value == TOUCH_BTN_OPEN;
    }

    /* write: the payload is the register the master will read next */
    if (!i2c_send_ack())
        return false;
    if (!i2c_read_byte(&reg))
        return false;
    s_touch_reg = reg;
    i2c_send_ack();
    return false;
}

/*
 * Wait for a START.  Requires an idle bus first so that SDA changes in the
 * middle of a byte are not mistaken for one.  Interrupts stay enabled here —
 * this waits up to a full poll period.
 */
static bool IRAM_ATTR i2c_wait_start (uint32_t t0, uint32_t timeout_ms)
{
    uint32_t spins = 0;

    while ((GPI & (SDA_BIT | SCL_BIT)) != (SDA_BIT | SCL_BIT))
    {
        if ((++spins & 0x3FF) == 0 && (millis() - t0) >= timeout_ms)
            return false;
    }

    for (;;)
    {
        uint32_t g = GPI; /* one read, so SDA and SCL are sampled together */

        if (!(g & SDA_BIT))
            return (g & SCL_BIT) != 0; /* SDA fell: a START if SCL was still high */
        if ((++spins & 0x3FF) == 0 && (millis() - t0) >= timeout_ms)
            return false;
    }
}

/* Serve poll cycles until the OPEN press has been taken, or we give up. */
static bool i2c_serve (uint32_t timeout_ms)
{
    uint32_t t0 = millis();

    s_touch_reg = 0;
    while ((millis() - t0) < timeout_ms)
    {
        if (!i2c_wait_start(t0, timeout_ms))
            return false;

        noInterrupts();
        bool answered = i2c_transaction();
        interrupts();

        if (answered)
            return true;
    }
    return false;
}

/* SDA idles as an input; the output latch is parked low so enabling the driver
   is all it takes to pull the line down.  No internal pull-ups — the bus is 5 V
   and has its own. */
static void i2c_bus_init (void)
{
    GPOC = SDA_BIT;
    pinMode(PIN_I2C_SDA, INPUT);
    pinMode(PIN_I2C_SCL, INPUT);
}

/* ── Open door: impersonate an OPEN button press on the touch controller ──── */
static void trigger_open_button (void)
{
    char message[64] = {0};
    bool ok;

    /* hold the real controller in reset so it lets go of the bus */
    digitalWrite(PIN_TOUCH_NRST, LOW);
    pinMode(PIN_TOUCH_NRST, OUTPUT);

    ok = i2c_serve(OPEN_TIMEOUT_MS);

    pinMode(PIN_TOUCH_NRST, INPUT); /* release reset — controller runs again */

    snprintf(message, sizeof(message), "Open %s", ok ? "triggered" : "timed out");
    s_mqtt.publish(TOPIC_STATUS, message);
}

/* ── MQTT message callback ─────────────────────────────────────────────────── */
static void mqtt_cb (char *topic, byte *payload, unsigned int plen)
{
    char message[24] = {0};
    if (strcmp(topic, TOPIC_OPEN) == 0)
    {
        s_open_req = true;
        return;
    }
    else if (strcmp(topic, TOPIC_HISTORY) == 0)
    {
        s_history_req = true;
        snprintf(message, sizeof(message), "History requested.");
        s_mqtt.publish(TOPIC_STATUS, message);
        return;
    }
    else if (strcmp(topic, TOPIC_MODE) == 0)
    {
        if (plen == 3 && memcmp(payload, "all", 3) == 0)
            s_mode_all = true;
        else if (plen == 2 && memcmp(payload, "me", 2) == 0)
            s_mode_all = false;

        snprintf(message, sizeof(message), "Mode all: %s", s_mode_all ? "enabled" : "disabled");
        s_mqtt.publish(TOPIC_STATUS, message);
        return;
    }
    else if (strcmp(topic, TOPIC_RESET) == 0)
    {
        s_reset_req = true;
        return;
    }
}

/* ── OTA update ───────────────────────────────────────────────────────────── */
/* espota.py (PlatformIO's "espota" upload protocol) pushes a new image to port
   8266; the Updater writes it into the free half of the flash and eboot swaps
   it in on the reboot below.  The device is reachable as "intercom.local"
   because wifi_connect() already registers that name with the mDNS responder,
   so ArduinoOTA.begin(false) is told not to touch mDNS itself — it would tear
   that responder down and rebuild it.  We lose only the _arduino._tcp
   advertisement, which nothing here uses.

   There is no serial console (GPIO1/GPIO3 are the RS-485 bus), so progress is
   reported over MQTT.  Once an update starts, ArduinoOTA.handle() blocks until
   it finishes or fails, so nothing else in loop() runs meanwhile. */
static void ota_init (void)
{
    ArduinoOTA.setHostname(MQTT_ID);
    ArduinoOTA.setPassword(s_ota_pass);

    ArduinoOTA.onStart([]() {
        s_ota_active = true;
        /* drop a queued open: trigger_open_button() blocks for up to a second
           with interrupts off, which would stall the transfer mid-image */
        s_open_req = false;
        s_mqtt.publish(TOPIC_STATUS, "OTA started");
        s_mqtt.loop(); /* flush before the transfer takes over the CPU */
    });

    ArduinoOTA.onEnd([]() {
        s_mqtt.publish(TOPIC_STATUS, "OTA complete — rebooting");
        s_mqtt.loop();
    });

    ArduinoOTA.onError([](ota_error_t error) {
        char message[48] = {0};
        snprintf(message, sizeof(message), "OTA failed (error %u)", (unsigned)error);
        s_ota_active = false;
        s_mqtt.publish(TOPIC_STATUS, message);
    });

    /* false: we manage mDNS ourselves in wifi_connect() */
    ArduinoOTA.begin(false);
}

/* ── WiFi connect (blocks up to 15 s) ────────────────────────────────────── */
static void wifi_connect (void)
{
    WiFi.mode(WIFI_STA);
    WiFi.begin(s_wifi_ssid, s_wifi_pass);
    uint32_t t = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t < 15000)
        delay(500);

    /* (re)start mDNS so we can resolve the broker by name on the home LAN.
       The router-assigned broker IP can change, so we look it up each connect. */
    if (WiFi.status() == WL_CONNECTED)
    {
        MDNS.end();
        MDNS.begin(MQTT_ID);
        ota_init();
    }
}

/* Resolve the broker endpoint.  If MQTT_HOST is a literal IP we use it with the
   default port; otherwise we discover the broker on the home LAN via mDNS
   service discovery (the C6 advertises "_mqtt._tcp").  This survives the C6's
   router-assigned IP changing.  Returns false if discovery was needed but found
   nothing, so the caller retries on the next loop. */
static bool resolve_broker (IPAddress &ip, uint16_t &port)
{
    if (ip.fromString(s_mqtt_host)) /* literal IP — use as-is */
    {
        port = MQTT_PORT;
        return true;
    }

    uint32_t n = MDNS.queryService("mqtt", "tcp");
    if (n == 0)
        return false;

    ip = MDNS.answerIP(0);
    port = MDNS.answerPort(0);
    MDNS.removeQuery();
    return true;
}

/* ── MQTT connect (up to 5 attempts) ─────────────────────────────────────── */
static void mqtt_connect (void)
{
    IPAddress broker;
    uint16_t broker_port;
    if (!resolve_broker(broker, broker_port))
        return; /* broker not resolved yet — retry on next loop */

    s_mqtt.setServer(broker, broker_port);
    s_mqtt.setCallback(mqtt_cb);
    for (int i = 0; i < 5 && !s_mqtt.connected(); i++)
    {
        s_mqtt.connect(MQTT_ID);
        delay(500);
    }
    if (!s_mqtt.connected())
        return;

    s_mqtt.subscribe(TOPIC_OPEN);
    s_mqtt.subscribe(TOPIC_HISTORY);
    s_mqtt.subscribe(TOPIC_MODE);
    s_mqtt.subscribe(TOPIC_RESET);
}

/* ── Arduino setup ────────────────────────────────────────────────────────── */
void setup (void)
{
    pinMode(PIN_RS485_DE, OUTPUT);
    digitalWrite(PIN_RS485_DE, LOW); /* start in RX mode */

    /* leave NRST high-Z so the touch controller boots and runs normally */
    pinMode(PIN_TOUCH_NRST, INPUT);
    i2c_bus_init();

    Serial.begin(250000); /* RS-485 bus baud rate — exact on ESP8266 */

    EEPROM.begin(sizeof(uint32_t));
    uint32_t reset_count = 0;
    EEPROM.get(EEPROM_RESET_ADDR, reset_count);
    reset_count++;
    EEPROM.put(EEPROM_RESET_ADDR, reset_count);
    EEPROM.commit();

    wifi_connect();
    mqtt_connect();

    ring_init(&rb);
    sm_init(&sm);

    char status[256] = {0};
    snprintf(status,
             sizeof(status),
             "Doorbell Controller\nVersion: %s\nReset Count: %d\nReset Reason: %s",
             FW_VERSION,
             reset_count,
             ESP.getResetReason().c_str());
    s_mqtt.publish(TOPIC_STATUS, status);
}

/* ── Arduino loop ─────────────────────────────────────────────────────────── */
void loop (void)
{
    ArduinoOTA.handle(); /* returns at once unless an update is in flight */

    if (WiFi.status() != WL_CONNECTED)
        wifi_connect();
    MDNS.update();
    if (!s_mqtt.connected())
        mqtt_connect();
    s_mqtt.loop();

    /* Accumulate incoming RS-485 bytes */
    while (Serial.available())
    {
        serial_receive_byte(&rb, &sm, (uint8_t)Serial.read());
    }

    if (s_open_req && !s_ota_active)
    {
        trigger_open_button();
        s_open_req = false;
    }

    if (s_reset_req)
    {
        s_reset_req = false;
        s_mqtt.publish(TOPIC_STATUS, "Rebooting...");
        s_mqtt.loop(); /* flush the outgoing publish before we reset */
        delay(200);
        ESP.restart();
    }
}