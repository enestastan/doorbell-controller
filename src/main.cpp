#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <ets_sys.h>
#include <twi.h>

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
#define TOUCH_I2C_ADDR   0x58 /* 7-bit address of the ATA2508           */
#define TOUCH_I2C_PARK   0x7F /* reserved address parked on while idle  */
#define TOUCH_REG_BTN_LO 0x75 /* buttons 1-4 bitmask register           */
#define TOUCH_BTN_OPEN   0x02 /* OPEN button bit within TOUCH_REG_BTN_LO */
#define TOUCH_I2C_HZ     100000
#define OPEN_TIMEOUT_MS  500 /* give up if the master never polls us */
#define SCL_SAMPLE_MS    300 /* window for the "is the master clocking?" probe */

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

static const char *s_wifi_ssid = WIFI_SSID;
static const char *s_wifi_pass = WIFI_PASS;
/* MQTT_HOST may be a literal IP or an mDNS name (e.g. "mydevice" / "mydevice.local") */
static const char *s_mqtt_host = MQTT_HOST;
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
static uint8_t s_cmd_remaining = 0;
static bool s_is_cmd_ring = false;

/* touch-controller impersonation state — written from the I2C event task */
static volatile uint8_t s_touch_reg = 0;       /* last register the master selected */
static volatile bool s_touch_answered = false; /* the OPEN press has been served   */
static bool s_i2c_started = false;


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

/* ── ATA2508 impersonation: I2C slave ─────────────────────────────────────── */

/*
 * Mask/unmask the pin's edge interrupt straight in the GPIO config register.
 * The core's I2C-slave ISRs are attached once by Wire.onRequest() and cannot be
 * re-attached after a detachInterrupt(), so this is how we keep the slave off
 * the bus (and off the CPU) while the real controller is running.
 */
static void i2c_irq_enable (uint8_t pin, bool on)
{
    ETS_GPIO_INTR_DISABLE();
    GPC(pin) &= ~(0xF << GPCI);
    if (on)
        GPC(pin) |= (CHANGE << GPCI);
    GPIEC = (1 << pin); /* clear a pending interrupt for this pin */
    ETS_GPIO_INTR_ENABLE();
}

/* Master finished a write — the payload is the register it wants to read next. */
static void i2c_on_receive (int len)
{
    (void)len;
    // while (Wire.available())
    s_touch_reg = (uint8_t)Wire.read();
}

/* Master issued a read — report the OPEN button once, then nothing pressed.
   Runs from the SDK event task while the ISR stretches the clock, so it must
   stay short: no logging, no MQTT. */
static void i2c_on_request (void)
{
    uint8_t value = 0x00;

    if (!s_touch_answered && s_touch_reg == TOUCH_REG_BTN_LO)
    {
        value = TOUCH_BTN_OPEN;
        s_touch_answered = true;
    }
    Wire.write(value);
}

static void i2c_slave_enable (bool on)
{
    if (!s_i2c_started)
        return;

    twi_setAddress(on ? TOUCH_I2C_ADDR : TOUCH_I2C_PARK);
    i2c_irq_enable(PIN_I2C_SDA, on);
    i2c_irq_enable(PIN_I2C_SCL, on);
}

/* Bring the slave up once at boot, parked off the bus. */
static void i2c_slave_init (void)
{
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, TOUCH_I2C_ADDR);
    Wire.setClock(TOUCH_I2C_HZ);
    Wire.onReceive(i2c_on_receive);
    Wire.onRequest(i2c_on_request); /* attaches the SDA/SCL edge ISRs */
    s_i2c_started = true;
    i2c_slave_enable(false);
}

/*
 * Diagnostic: count SCL transitions over `ms` by polling the pin.  Reads only —
 * no interrupts touched, no bus participation.  Tells us whether the ESP is
 * electrically seeing the master's clock at all.  Delete once the trigger works.
 */
static uint32_t scl_edges (uint32_t ms)
{
    uint32_t t = millis();
    uint32_t n = 0;
    int last = digitalRead(PIN_I2C_SCL);

    while ((millis() - t) < ms)
    {
        int now = digitalRead(PIN_I2C_SCL);
        if (now != last)
        {
            n++;
            last = now;
        }
        optimistic_yield(1000);
    }
    return n;
}

/* Readback of a pin's GPIO interrupt-type field — proves the unmask took. */
static inline uint8_t gpc_int_mode (uint8_t pin)
{
    return (GPC(pin) >> GPCI) & 0xF;
}

/* ── Open door: impersonate an OPEN button press on the touch controller ──── */
static void trigger_open_button (void)
{
    char message[96] = {0};
    uint32_t t, edges;
    uint8_t gpc_sda, gpc_scl;

    /* Answer as 0x58 before resetting the real controller, not after: a poll
       that nobody ACKs can make the master's driver drop the device for good.
       During the overlap both parts ACK and both report "no button", which the
       bus resolves as a wired-AND. */
    s_touch_reg = 0;
    s_touch_answered = false;
    i2c_slave_enable(true);
    gpc_sda = gpc_int_mode(PIN_I2C_SDA); /* sampled while enabled, not after */
    gpc_scl = gpc_int_mode(PIN_I2C_SCL);

    digitalWrite(PIN_TOUCH_NRST, LOW);
    pinMode(PIN_TOUCH_NRST, OUTPUT);

    edges = scl_edges(SCL_SAMPLE_MS);

    t = millis();
    while (!s_touch_answered && (millis() - t) < OPEN_TIMEOUT_MS)
        delay(1); /* yields so the I2C event task can run */

    i2c_slave_enable(false);
    pinMode(PIN_TOUCH_NRST, INPUT); /* release reset — controller runs again */

    snprintf(message,
             sizeof(message),
             "Open %s (scl edges %u/%ums, gpc sda %u scl %u, last reg %02X)",
             s_touch_answered ? "injected" : "timed out",
             edges,
             SCL_SAMPLE_MS,
             gpc_sda,
             gpc_scl,
             s_touch_reg);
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
    i2c_slave_init();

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

    if (s_open_req)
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