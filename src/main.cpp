#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>

/* ── pin definitions ──────────────────────────────────────────────────────── */
/* GPIO1=TX and GPIO3=RX are the RS-485 UART (Arduino Serial).               */
#define PIN_RS485_DE 12 /* D6 → MAX485 DE + /RE                             */
#define PIN_TOUCH    14 /* D5 → 1 kΩ → copper tape (OPEN button injection) */

/* ── NA-DE V-BUS7 protocol constants ──────────────────────────────────────── */
#define MY_ADDR      0x10
#define CENTRAL_ADDR 0xFE
#define CENTRAL_A    0x01 /* building door */
#define CENTRAL_B    0x02 /* garden door   */

#define CMD_PING_REQ   0xE1
#define CMD_PING_REPLY 0xE2
#define CMD_RING       0xB0
#define CMD_OPEN       0x92

#define OPEN_PULSE_MS 100 /* copper-tape pulse duration      */

/* ── WiFi / MQTT configuration (values injected from secrets.ini) ─────────── */
#ifndef AP_SSID
#error "AP_SSID not defined — copy secrets.ini.example to secrets.ini"
#endif
#ifndef AP_PASS
#error "AP_PASS not defined — copy secrets.ini.example to secrets.ini"
#endif
#ifndef MQTT_HOST
#error "MQTT_HOST not defined — copy secrets.ini.example to secrets.ini"
#endif

static const char *s_ap_ssid = AP_SSID;
static const char *s_ap_pass = AP_PASS;
static const char *s_mqtt_host = MQTT_HOST;
static const int MQTT_PORT = 1883;
static const char *MQTT_ID = "nodemcu-intercom";

static const char *TOPIC_RING = "intercom/ring";
static const char *TOPIC_OPEN = "intercom/open";
static const char *TOPIC_STATUS = "intercom/status";

#ifdef DEBUG_COMMANDS
/* Published by hub → received by us */
static const char *TOPIC_DBG_UART_SEND = "debug/uart_send";
static const char *TOPIC_DBG_GPIO_SET = "debug/gpio_set";
static const char *TOPIC_DBG_GPIO_GET = "debug/gpio_get";
static const char *TOPIC_DBG_OPEN = "debug/open_door";
/* Published by us → received by hub */
static const char *TOPIC_DBG_UART_RECV = "debug/uart_recv";
static const char *TOPIC_DBG_GPIO_STATE = "debug/gpio_state";
#endif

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

/* ── ring buffer (16-byte, uint8, power-of-two wrap) ─────────────────────── */
#define RB_SIZE 16u /* must be a power of two */
#define RB_MASK (RB_SIZE - 1u)

struct RingBuf
{
    uint8_t buf[RB_SIZE];
    uint8_t head; /* read  index */
    uint8_t tail; /* write index */
    uint8_t count;
};

static inline bool rb_full (const RingBuf *rb)
{
    return rb->count == RB_SIZE;
}
static inline bool rb_empty (const RingBuf *rb)
{
    return rb->count == 0;
}

/* Always writes; when full, advances head to discard the oldest byte. */
static inline void rb_push (RingBuf *rb, uint8_t b)
{
    rb->buf[rb->tail] = b;
    rb->tail = (rb->tail + 1u) & RB_MASK;
    if (rb_full(rb))
        rb->head = (rb->head + 1u) & RB_MASK; /* drop oldest */
    else
        rb->count++;
}

/* Returns false if the buffer is empty; *out is untouched in that case. */
static inline bool rb_pop (RingBuf *rb, uint8_t *out)
{
    if (rb_empty(rb))
        return false;
    *out = rb->buf[rb->head];
    rb->head = (rb->head + 1u) & RB_MASK;
    rb->count--;
    return true;
}

/* Peek at the front byte without consuming it. */
static inline bool rb_peek (const RingBuf *rb, uint8_t *out)
{
    if (rb_empty(rb))
        return false;
    *out = rb->buf[rb->head];
    return true;
}

/* Peek at the back byte without consuming it. */
static inline bool rb_peek_back (const RingBuf *rb, uint8_t *out)
{
    if (rb_empty(rb))
        return false;
    *out = rb->buf[rb->tail - 1u];
    return true;
}

/* ── runtime state ────────────────────────────────────────────────────────── */
static RingBuf s_ring_buffer = {}; /* general-purpose ring buffer, ready to use */
static WiFiClient s_wifi;
static PubSubClient s_mqtt(s_wifi);

static volatile bool s_open_req = false;
static uint8_t s_cmd_remaining = 0;
static bool s_is_cmd_ring = false;


/* ── RS-485 half-duplex transmit ──────────────────────────────────────────── */
static void rs485_send (const uint8_t *data, uint8_t len)
{
    digitalWrite(PIN_RS485_DE, HIGH);
    delayMicroseconds(4); /* 1-bit settling */
    Serial.write(data, len);
    Serial.flush(); /* wait for last stop bit to leave shift reg */
    delayMicroseconds(4);
    digitalWrite(PIN_RS485_DE, LOW);
}

/* ── Copper-tape capacitive injection (80–150 ms pulse) ──────────────────── */
static void trigger_open_button (void)
{
    digitalWrite(PIN_TOUCH, HIGH);
    delay(OPEN_PULSE_MS);
    digitalWrite(PIN_TOUCH, LOW);
}

/* ── (DEBUG) Parse "E1 00 10 01 00" or "E100100100" → raw bytes → RS-485 ── */
#ifdef DEBUG_COMMANDS
static void debug_uart_send (const char *hex)
{
    uint8_t buf[32];
    uint8_t len = 0;
    const char *p = hex;
    while (*p && len < (uint8_t)sizeof(buf))
    {
        while (*p == ' ' || *p == ':')
            p++;
        if (!*p)
            break;
        char b[3] = {p[0], p[1] ? p[1] : '0', '\0'};
        buf[len++] = (uint8_t)strtoul(b, NULL, 16);
        p += (p[1] ? 2 : 1);
    }
    if (len > 0)
        rs485_send(buf, len);
}
#endif

/* ── MQTT message callback ─────────────────────────────────────────────────── */
static void mqtt_cb (char *topic, byte *payload, unsigned int plen)
{
    if (strcmp(topic, TOPIC_OPEN) == 0)
    {
        s_open_req = true;
        return;
    }

#ifdef DEBUG_COMMANDS
    char msg[80] = {0};
    unsigned int n = plen < sizeof(msg) - 1 ? plen : sizeof(msg) - 1;
    memcpy(msg, payload, n);

    if (strcmp(topic, TOPIC_DBG_UART_SEND) == 0)
    {
        /* Send arbitrary hex bytes over RS-485 UART for USB/UART loopback test */
        debug_uart_send(msg);
    }
    else if (strcmp(topic, TOPIC_DBG_GPIO_SET) == 0)
    {
        /* Payload: "pin,value" e.g. "14,1" — set any GPIO HIGH or LOW */
        int pin = 0, val = 0;
        if (sscanf(msg, "%d,%d", &pin, &val) == 2)
        {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, val ? HIGH : LOW);
        }
    }
    else if (strcmp(topic, TOPIC_DBG_GPIO_GET) == 0)
    {
        /* Payload: "pin" — read GPIO and publish state back */
        int pin = atoi(msg);
        int state = digitalRead(pin);
        char resp[24];
        snprintf(resp, sizeof(resp), "%d,%d", pin, state);
        s_mqtt.publish(TOPIC_DBG_GPIO_STATE, resp);
    }
    else if (strcmp(topic, TOPIC_DBG_OPEN) == 0)
    {
        /* Force door open sequence without waiting for ring */
        s_open_req = true;
    }
#endif
}

/* ── WiFi connect (blocks up to 15 s) ────────────────────────────────────── */
static void wifi_connect (void)
{
    WiFi.mode(WIFI_STA);
    WiFi.begin(s_ap_ssid, s_ap_pass);
    uint32_t t = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t < 15000)
        delay(500);
}

/* ── MQTT connect (up to 5 attempts) ─────────────────────────────────────── */
static void mqtt_connect (void)
{
    s_mqtt.setServer(s_mqtt_host, MQTT_PORT);
    s_mqtt.setCallback(mqtt_cb);
    for (int i = 0; i < 5 && !s_mqtt.connected(); i++)
    {
        s_mqtt.connect(MQTT_ID);
        delay(500);
    }
    if (!s_mqtt.connected())
        return;

    s_mqtt.subscribe(TOPIC_OPEN);
#ifdef DEBUG_COMMANDS
    s_mqtt.subscribe(TOPIC_DBG_UART_SEND);
    s_mqtt.subscribe(TOPIC_DBG_GPIO_SET);
    s_mqtt.subscribe(TOPIC_DBG_GPIO_GET);
    s_mqtt.subscribe(TOPIC_DBG_OPEN);
#endif
}

/* ── Arduino setup ────────────────────────────────────────────────────────── */
void setup (void)
{
    pinMode(PIN_RS485_DE, OUTPUT);
    pinMode(PIN_TOUCH, OUTPUT);
    digitalWrite(PIN_RS485_DE, LOW); /* start in RX mode */
    digitalWrite(PIN_TOUCH, LOW);

    Serial.begin(250000); /* RS-485 bus baud rate — exact on ESP8266 */

    wifi_connect();
    mqtt_connect();
}

/* ── Arduino loop ─────────────────────────────────────────────────────────── */
void loop (void)
{
    if (WiFi.status() != WL_CONNECTED)
        wifi_connect();
    if (!s_mqtt.connected())
        mqtt_connect();
    s_mqtt.loop();

    /* Accumulate incoming RS-485 bytes, discard until frame-start marker */
    while (Serial.available())
    {
        rb_push(&s_ring_buffer, (uint8_t)Serial.read());
        uint8_t byte = 0;
        if (rb_peek_back(&s_ring_buffer, &byte) && (byte == CMD_OPEN || byte == CMD_RING))
        {
            s_cmd_remaining = 3; /* expect 00 and ADDR bytes including CMD_OPEN */
        }

        if (byte == CMD_RING)
        {
            s_is_cmd_ring = true;
        }

        if (s_cmd_remaining > 0)
        {
            s_cmd_remaining--;
            if (s_cmd_remaining == 0)
            {
                char payload[32] = {0};
                if (rb_peek_back(&s_ring_buffer, &byte) && byte == MY_ADDR)
                {
                    if (s_is_cmd_ring)
                    {
                        snprintf(payload, sizeof(payload), "{\"door\":\"%s\"}", "building");
                        s_mqtt.publish(TOPIC_RING, payload);
                        s_is_cmd_ring = false;
                    }
                    else
                    {
                        snprintf(payload, sizeof(payload), "status: open_button_pressed");
                        s_mqtt.publish(TOPIC_STATUS, payload);
                    }
                }
            }
        }
    }

    if (s_open_req)
    {
        trigger_open_button();
        s_open_req = false;
    }
}
