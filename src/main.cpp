#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>

/* ── pin definitions ──────────────────────────────────────────────────────── */
/* GPIO1=TX and GPIO3=RX are the RS-485 UART (Arduino Serial).               */
#define PIN_RS485_DE 12 /* D6 → MAX485 DE + /RE                             */
#define PIN_TOUCH    14 /* D5 → 1 kΩ → copper tape (OPEN button injection) */

/* ── NA-DE V-BUS7 protocol constants ──────────────────────────────────────── */
#define MY_ADDR       0x10
#define CENTRAL_A     0x01 /* building door */
#define CENTRAL_B     0x02 /* garden door   */
#define H1_MARKER     0xE1
#define CMD_RING      0xB0
#define H2_IDLE       0xE2
#define H2_OPEN       0x92
#define TURNAROUND_US 130 /* µs between H1 end and H2 start */
#define OPEN_PULSE_MS 100 /* copper-tape pulse duration      */

/* ── WiFi / MQTT configuration (values injected from secrets.ini) ─────────── */
#ifndef AP_SSID
#  error "AP_SSID not defined — copy secrets.ini.example to secrets.ini"
#endif
#ifndef AP_PASS
#  error "AP_PASS not defined — copy secrets.ini.example to secrets.ini"
#endif
#ifndef MQTT_HOST
#  error "MQTT_HOST not defined — copy secrets.ini.example to secrets.ini"
#endif

static const char *s_ap_ssid   = AP_SSID;
static const char *s_ap_pass   = AP_PASS;
static const char *s_mqtt_host = MQTT_HOST;
static const int   MQTT_PORT   = 1883;
static const char *MQTT_ID     = "nodemcu-intercom";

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

/* ── runtime state ────────────────────────────────────────────────────────── */
static WiFiClient s_wifi;
static PubSubClient s_mqtt(s_wifi);

static volatile bool s_open_req = false;
static uint8_t s_rx_buf[16];
static uint8_t s_rx_len = 0;
static uint32_t s_last_rx = 0;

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

/* ── Send H2 response in the 130 µs turnaround window ────────────────────── */
static void send_h2 (bool open)
{
    delayMicroseconds(TURNAROUND_US);
    uint8_t h2[4] = {open ? (uint8_t)H2_OPEN : (uint8_t)H2_IDLE, 0x00, MY_ADDR, 0x01};
    rs485_send(h2, 4);
}

/* ── Copper-tape capacitive injection (80–150 ms pulse) ──────────────────── */
static void trigger_open_button (void)
{
    digitalWrite(PIN_TOUCH, HIGH);
    delay(OPEN_PULSE_MS);
    digitalWrite(PIN_TOUCH, LOW);
}

/* ── Process a complete RS-485 frame ─────────────────────────────────────── */
static void handle_frame (uint8_t *frame, uint8_t len)
{
    /* H1 poll addressed to our slot: send H2 (open or idle) */
    if (len == 5 && frame[0] == H1_MARKER && frame[2] == MY_ADDR)
    {
        bool do_open = s_open_req;
        if (s_open_req)
            s_open_req = false;

        send_h2(do_open);

        if (do_open)
        {
            trigger_open_button();
            s_mqtt.publish(TOPIC_STATUS, "{\"action\":\"opened\"}");
        }
        return;
    }

    /* 9-byte ring frame addressed to us */
    if (len == 9 && frame[0] == H1_MARKER && frame[5] == CMD_RING && frame[7] == MY_ADDR)
    {
        char payload[48];
        snprintf(payload,
                 sizeof(payload),
                 "{\"door\":\"%s\"}",
                 frame[2] == CENTRAL_A ? "building" : "garden");
        s_mqtt.publish(TOPIC_RING, payload);
    }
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
        uint8_t b = (uint8_t)Serial.read();
        if (s_rx_len == 0 && b != H1_MARKER)
            continue;
        if (s_rx_len < (uint8_t)sizeof(s_rx_buf))
            s_rx_buf[s_rx_len++] = b;
        else
            s_rx_len = 0;
        s_last_rx = millis();
    }

    /* Frame complete when no new bytes for >1 ms (inter-frame gap ~18 ms) */
    if (s_rx_len > 0 && millis() - s_last_rx > 1)
    {
#ifdef DEBUG_COMMANDS
        /* Forward raw frame as hex string so hub can relay to Telegram */
        char hex[sizeof(s_rx_buf) * 3 + 1] = {0};
        for (uint8_t i = 0; i < s_rx_len; i++)
            sprintf(hex + i * 3, "%02X ", s_rx_buf[i]);
        s_mqtt.publish(TOPIC_DBG_UART_RECV, hex);
#endif
        handle_frame(s_rx_buf, s_rx_len);
        s_rx_len = 0;
    }
}
