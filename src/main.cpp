#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <PubSubClient.h>

/* ── pin definitions ──────────────────────────────────────────────────────── */
/* GPIO1=TX and GPIO3=RX are the RS-485 UART (Arduino Serial).               */
#define PIN_RS485_DE 12 /* D6 → MAX485 DE + /RE       */
#define PIN_SERVO    5  /* D1 → SG90 signal wire      */

/* ── NA-DE V-BUS7 protocol constants ──────────────────────────────────────── */
#define MY_ADDR      0x10
#define CENTRAL_ADDR 0xFE
#define CENTRAL_A    0x01 /* building door */
#define CENTRAL_B    0x02 /* garden door   */

#define CMD_PING_REQ   0xE1
#define CMD_PING_REPLY 0xE2
#define CMD_RING       0xB0
#define CMD_OPEN       0x92

#define OPEN_PULSE_MS     100 /* button hold duration (ms)       */
#define SERVO_REST        10  /* ~0°  — arm lifted off button    */
#define SERVO_PRESS       110 /* ~90° — arm pressing button      */
#define SERVO_TRAVEL_MS   500 /* SG90 travel time to full swing  */
#define EEPROM_RESET_ADDR 0   /* uint32_t reset counter at byte 0 */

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

/* ── SG90 servo button press ─────────────────────────────────────────────── */
static void trigger_open_button (void)
{
    char message[24] = {0};
    analogWrite(PIN_SERVO, SERVO_PRESS);
    delay(SERVO_TRAVEL_MS);
    delay(OPEN_PULSE_MS);
    analogWrite(PIN_SERVO, SERVO_REST);
    delay(SERVO_TRAVEL_MS);
    analogWrite(PIN_SERVO, 0); /* stop PWM to prevent jitter at rest */
    snprintf(message, sizeof(message), "Open button triggered");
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

    analogWriteFreq(50);
    analogWrite(PIN_SERVO, SERVO_REST);
    delay(400); /* let servo reach rest position on boot */
    analogWrite(PIN_SERVO, 0);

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