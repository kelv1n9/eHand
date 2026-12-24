#include "EncButton.h"
#include "DataTransfer.h"
#include <EEPROM.h>
#include <Vcc.h>

// #define DEBUG_eHand

#ifdef DEBUG_eHand
#include "printf.h"
#define DBG(...)             \
    do                       \
    {                        \
        printf(__VA_ARGS__); \
    } while (0)
#else
#define DBG(...) \
    do           \
    {            \
    } while (0)
#endif

#define NAME "eHand"
#define VERSION "2.6.0"

// PINS
#define LED_PIN 6
#define PTT_BUTTON_PIN 2
#define ENCODER_A_PIN 4
#define ENCODER_B_PIN 3
#define ENCODER_SWITCH_PIN 5

// CONSTANTS
#define LOW_BATT_VOLT 3600
#define MID_BATT_VOLT 3900
#define BATT_SAMPLE_MS 20000
#define LED_BLINK_MS 10000
#define SAVE_DELAY_MS 10000
#define PTT_RELEASE_MS 50
#define TX_LIMIT_MS 120000
#define RADIO_CHECK_MS 1000

// SETTINGS LOCK
#define UNLOCK_HOLD_MS 2000
#define UNLOCK_TIME_MS 10000
#define RESET_WAIT_MS 10000

// Beacon
#define BEACON_TONE 500
#define BEACON_ON_MS 500
#define BEACON_PERIOD_MAX_MS 5000

// PARROT
#define MIN_DURATION_MS 50
#define COOLDOWN_MS 500

// SCANNER
#define DWELL_MS 500

// SOS
#define SOS_FREQ 800
#define SOS_TIME_UNIT 100

const uint8_t channels[] = {24, 50, 73};
#define CHANNEL_COUNT (sizeof(channels) / sizeof(channels[0]))

Vcc vcc(1);

Button PTT(PTT_BUTTON_PIN);
EncButton encoder(ENCODER_A_PIN, ENCODER_B_PIN, ENCODER_SWITCH_PIN);

struct Settings
{
    uint8_t channel;
    uint8_t volume;
    uint8_t dataRateIdx;
    uint8_t txPowerIdx;
    uint8_t rogerEnabled;
} config;

bool isConfigEdited;
bool prevStreaming = false;
bool rogerLock = false;
bool rogerEnabled = true;
bool isTx = false;
bool pttLocked = false;
bool isInvisibleMode = false;
bool releasePending = false;
uint8_t channelIdx = 0;
uint8_t channel = channels[channelIdx];
uint8_t volume = 4;
uint8_t maxVolume = 7;
uint8_t dataRateIdx = 0;
uint8_t txPowerIdx = 2;
uint16_t beaconPeriod = 1000;
uint32_t nextBlinkAt;
uint32_t releaseAt;
uint32_t txStartedAt;
uint32_t configLastChangeTime;

uint8_t receivedPacket[BUFFER_SIZE];

// =========================== TRANSMISSION =============================== //

void applyChannel()
{
    RadioLock lock;
    radio.setChannel(channel);
    DBG("Channel: %u\n", channel);
}

void applyDataRate()
{
    RadioLock lock;
    switch (dataRateIdx)
    {
    case 0:
        radio.setDataRate(RF24_250KBPS);
        DBG("Data Rate: 250kbps\n");
        break;
    case 1:
        radio.setDataRate(RF24_1MBPS);
        DBG("Data Rate: 1Mbps\n");
        break;
    case 2:
        radio.setDataRate(RF24_2MBPS);
        DBG("Data Rate: 2Mbps\n");
        break;
    }
}

void applyTxPower()
{
    RadioLock lock;
    switch (txPowerIdx)
    {
    case 0:
        radio.setPALevel(RF24_PA_MIN);
        DBG("Tx Power: MIN\n");
        break;
    case 1:
        radio.setPALevel(RF24_PA_LOW);
        DBG("Tx Power: LOW\n");
        break;
    case 2:
        radio.setPALevel(RF24_PA_HIGH);
        DBG("Tx Power: HIGH\n");
        break;
    case 3:
        radio.setPALevel(RF24_PA_MAX);
        DBG("Tx Power: MAX\n");
        break;
    }
}

void applyVolume()
{
    setVolume(volume);
    DBG("Volume: %u\n", volume);
}

// =========================== BLINKER =============================== //

struct Blinker
{
    enum BlinkState
    {
        BL_IDLE,
        BL_OFF,
        BL_ON,
        BL_POST
    } state = BL_IDLE;

    uint8_t remaining;
    uint8_t start_count;
    uint16_t pre_ms;
    uint16_t post_ms;
    uint16_t off_ms = 200;
    uint16_t on_ms = 200;
    uint32_t tmark;

    bool use_pre;
    bool resume_high;
    bool repeat;
    bool enabled = true;

    void begin()
    {
        pinMode(LED_PIN, OUTPUT);
        digitalWrite(LED_PIN, LOW);
        state = BL_IDLE;
        remaining = 0;
        tmark = 0;
        use_pre = false;
        start_count = 0;
        repeat = false;
    }

    void startEx(uint8_t count, uint16_t on, uint16_t off, uint16_t pre, uint16_t post, bool resumeHigh, bool rep = false)
    {
        if (!enabled)
        {
            return;
        }

        on_ms = on;
        off_ms = off;
        pre_ms = pre;
        post_ms = post;
        resume_high = resumeHigh;

        repeat = rep;
        start_count = count;
        remaining = count;
        state = BL_OFF;
        use_pre = (pre_ms > 0);

        tmark = millis();
    }

    void stop()
    {
        digitalWrite(LED_PIN, LOW);
        state = BL_IDLE;
        remaining = 0;
        use_pre = false;
        repeat = false;
        start_count = 0;
    }

    bool active()
    {
        return state != BL_IDLE;
    }

    void tick()
    {
        if (!enabled)
        {
            if (state != BL_IDLE)
            {
                digitalWrite(LED_PIN, LOW);
                state = BL_IDLE;
                remaining = 0;
                use_pre = false;
            }
            return;
        }

        if (state == BL_IDLE)
            return;

        switch (state)
        {
        case BL_OFF:
        {
            uint16_t wait = use_pre ? pre_ms : off_ms;
            if ((millis() - tmark) >= wait)
            {
                digitalWrite(LED_PIN, HIGH);
                tmark = millis();
                state = BL_ON;
                use_pre = false;
            }
        }
        break;

        case BL_ON:
            if ((millis() - tmark) >= on_ms)
            {
                digitalWrite(LED_PIN, LOW);
                tmark = millis();

                if (remaining > 0)
                    remaining--;

                if (remaining == 0)
                {
                    if (repeat)
                    {
                        remaining = start_count;
                        state = BL_OFF;
                        use_pre = (pre_ms > 0);
                        tmark = millis();
                    }
                    else
                    {
                        state = (post_ms > 0) ? BL_POST : BL_IDLE;
                        if (state == BL_IDLE && resume_high)
                            digitalWrite(LED_PIN, HIGH);
                    }
                }
                else
                {
                    state = BL_OFF;
                }
            }
            break;

        case BL_POST:
            if ((millis() - tmark) >= post_ms)
            {
                if (resume_high)
                    digitalWrite(LED_PIN, HIGH);
                else
                    digitalWrite(LED_PIN, LOW);
                state = BL_IDLE;
            }
            break;

        default:
            break;
        }
    }
} blinker;

// =========================== SETTINGS LOCK =============================== //

struct SettingsLock
{
    bool opened = false;
    bool ignoreHold = false;
    bool holding = false;
    uint32_t heldAt;
    uint32_t usedAt;

    void open()
    {
        opened = true;
        touch();
        blinker.stop();
        DBG("Settings unlocked\n");
    }

    void close()
    {
        if (!opened)
            return;
        opened = false;
        blinker.stop();
        DBG("Settings locked\n");
    }

    void touch()
    {
        usedAt = millis();
    }

    void refuse()
    {
        if (!blinker.active())
            blinker.startEx(2, 30, 60, 0, 200, isStreaming);
    }

    void tick()
    {
        if (!encoder.pressing())
        {
            holding = false;
            ignoreHold = false;
        }
        else if (PTT.pressing() || encoder.turn())
        {
            ignoreHold = true;
        }
        else if (!ignoreHold && !holding)
        {
            holding = true;
            heldAt = millis();
        }
        else if (!ignoreHold && millis() - heldAt >= UNLOCK_HOLD_MS)
        {
            ignoreHold = true;
            if (opened)
                close();
            else
                open();
        }

        if (opened && millis() - usedAt >= UNLOCK_TIME_MS)
            close();
        if (opened && !blinker.active())
            blinker.startEx(1, 60, 60, 300, 0, false, true);
    }
} settingsLock;

// =========================== BEACON =============================== //

struct Beacon
{
    enum BeaconState
    {
        IDLE,
        BURST,
        GAP
    } state = IDLE;

    uint32_t t0;
    bool enabled;

    void startBurst()
    {
        setBeaconTone(BEACON_TONE);
        setBeaconMode(true);
        transmit();
        isTx = true;
        state = BURST;
        t0 = millis();
        blinker.startEx(1, BEACON_ON_MS, 0, 0, 0, false);
        DBG("Sending beacon...\n");
    }

    void stopBurst()
    {
        setBeaconMode(false);
        blinker.stop();
        receive();
        isTx = false;
        state = GAP;
        t0 = millis();
    }

    void enter()
    {
        blinker.startEx(4, 50, 50, 0, 0, false);
        startBurst();
        enabled = true;
        DBG("Started beacon mode\n");
    }

    void exit()
    {
        receive();
        setBeaconMode(false);
        enabled = false;
        isTx = false;
        blinker.stop();
        state = IDLE;
        DBG("Exiting beacon mode\n");
    }

    void tick()
    {
        uint32_t dt = millis() - t0;

        if (state == BURST && dt >= BEACON_ON_MS)
        {
            stopBurst();
        }
        else if (state == GAP && dt >= beaconPeriod)
        {
            startBurst();
        }
    }
} beacon;

// =========================== PARROT =============================== //

struct Parrot
{
    enum ParrotState
    {
        P_IDLE,
        P_MEASURE,
        P_COOLDOWN,
        P_PLAY
    } state = P_IDLE;

    uint32_t t_on;
    uint32_t t_play;
    uint32_t t_dur;
    bool enabled;

    void toggle()
    {
        enabled = !enabled;
        state = P_IDLE;
        receive();
        blinker.startEx(5, 50, 50, 0, 0, false);
        DBG("Parrot %s\n", enabled ? "ON" : "OFF");
    }

    void tick()
    {
        switch (state)
        {
        case P_IDLE:
            if (isStreaming)
            {
                t_on = millis();
                state = P_MEASURE;
                digitalWrite(LED_PIN, HIGH);
                DBG("[MEASURE] RX start: %lu ms\n", millis());
            }
            break;

        case P_MEASURE:
            if (!isStreaming)
            {
                uint32_t dur = millis() - t_on;
                DBG("[MEASURE] RX end: %lu ms, dur=%lu ms\n", millis(), dur);
                if (dur >= MIN_DURATION_MS)
                {
                    t_dur = dur;
                    t_on = millis() + COOLDOWN_MS;
                    state = P_COOLDOWN;
                    DBG("[COOLDOWN] wait=%lu ms, TX dur=%lu ms\n", COOLDOWN_MS, t_dur);
                }
                else
                {
                    state = P_IDLE;
                    DBG("[MEASURE] ignored (short)\n");
                }

                digitalWrite(LED_PIN, LOW);
            }
            break;

        case P_COOLDOWN:
            if (millis() >= t_on)
            {
                transmit();
                t_play = millis() + t_dur;
                state = P_PLAY;
                digitalWrite(LED_PIN, HIGH);
                DBG("[PLAY] TX start: %lu ms, dur=%lu ms\n", millis(), t_dur);
            }
            break;

        case P_PLAY:
            if (millis() >= t_play)
            {
                receive();
                state = P_IDLE;
                digitalWrite(LED_PIN, LOW);
                DBG("[PLAY] TX end: %lu ms\n", millis());
            }
            break;
        }
    }
} parrot;

// =========================== SCANNER =============================== //

struct Scanner
{
    uint8_t chIdx;
    uint8_t rateIdx;
    uint8_t homeChannelIdx;
    uint8_t homeRateIdx;
    uint32_t t_last;
    bool found;
    bool enabled;

    void enter()
    {
        enabled = true;
        homeChannelIdx = channelIdx;
        homeRateIdx = dataRateIdx;
        chIdx = 0;
        rateIdx = 0;
        found = false;
        applyChannel();
        applyDataRate();
        blinker.startEx(1, 60, 60, 0, 0, false, true);
        DBG("Started scanning mode\n");
    }

    void exit()
    {
        if (!found)
        {
            channelIdx = homeChannelIdx;
            channel = channels[channelIdx];
            dataRateIdx = homeRateIdx;
            applyChannel();
            applyDataRate();
        }
        enabled = false;
        found = false;
        blinker.stop();
        DBG("Exited scanning mode\n");
    }

    void tick()
    {
        if (!enabled)
            return;

        if (isStreaming)
        {
            if (millis() - t_last > 500)
            {
                found = true;
                blinker.stop();
                DBG("Stable signal detected! Channel %u, RateIdx %u\n", channel, dataRateIdx);
                exit();
                blinker.startEx(2, 100, 100, 500, 0, true);
            }
            return;
        }

        if (millis() - t_last >= DWELL_MS && !found)
        {
            rateIdx++;
            if (rateIdx >= 3)
            {
                rateIdx = 0;
                chIdx++;
                if (chIdx >= CHANNEL_COUNT)
                    chIdx = 0;
            }
            channelIdx = chIdx;
            dataRateIdx = rateIdx;
            channel = channels[chIdx];
            applyChannel();
            applyDataRate();
            t_last = millis();
            DBG("Scanning: channel=%u, rateIdx=%u\n", channel, dataRateIdx);
        }
    }
} scanner;

// =========================== SOS =============================== //

struct SOSPlayer
{
    uint8_t step;
    uint32_t tNext;
    bool active;

    void start()
    {
        active = true;
        step = 0;
        tNext = 0;
    }

    void tick()
    {
        if (!active)
            return;
        if (tNext != 0 && millis() < tNext)
            return;

        switch (step)
        {
        case 0:
            playTone(SOS_FREQ, SOS_TIME_UNIT);
            tNext = millis() + SOS_TIME_UNIT + 3 * SOS_TIME_UNIT;
            step = 1;
            break;

        case 1:
            playTone(SOS_FREQ, 3 * SOS_TIME_UNIT);
            tNext = millis() + SOS_TIME_UNIT + 3 * SOS_TIME_UNIT;
            step = 2;
            break;

        case 2:
            playTone(SOS_FREQ, SOS_TIME_UNIT);
            tNext = millis() + SOS_TIME_UNIT;
            step = 3;
            break;

        default:
            active = false;
            break;
        }
    }
} SOS;

// =========================== COMMON FUNCTIONS =============================== //

bool isLowBattery()
{
    static bool low = false;
    static uint32_t nextSampleAt;

    if (millis() >= nextSampleAt)
    {
        uint16_t volts = vcc.Read_Volts() * 1000;
        DBG("Battery: %u mV\n", volts);
        low = (volts <= LOW_BATT_VOLT);
        nextSampleAt = millis() + BATT_SAMPLE_MS;
    }
    return low;
}

void markConfigEdited()
{
    isConfigEdited = true;
    configLastChangeTime = millis();
}

void loadSettings()
{
    EEPROM.get(0, config);

    Settings stored = config;
    bool channelOk = false;
    for (uint8_t i = 0; i < CHANNEL_COUNT; i++)
    {
        if (config.channel == channels[i])
        {
            channelIdx = i;
            channelOk = true;
            break;
        }
    }

    if (!channelOk)
        config.channel = channel;
    if (config.volume > maxVolume)
        config.volume = volume;
    if (config.dataRateIdx > 2)
        config.dataRateIdx = dataRateIdx;
    if (config.txPowerIdx > 3)
        config.txPowerIdx = txPowerIdx;
    if (config.rogerEnabled > 1)
        config.rogerEnabled = rogerEnabled ? 1 : 0;

    if (memcmp(&stored, &config, sizeof(config)) != 0)
        EEPROM.put(0, config);

    volume = config.volume;
    dataRateIdx = config.dataRateIdx;
    channel = config.channel;
    txPowerIdx = config.txPowerIdx;
    rogerEnabled = (config.rogerEnabled != 0);
}

bool resetLinkSettings()
{
    delay(50);
    if (digitalRead(PTT_BUTTON_PIN) != LOW)
        return false;

    channelIdx = 0;
    config.channel = channel = channels[channelIdx];
    config.dataRateIdx = dataRateIdx = 0;
    EEPROM.put(0, config);
    return true;
}

void applySettings()
{
    applyChannel();
    applyDataRate();
    applyTxPower();
    applyVolume();
}

void startRadio()
{
    bool ok = radioBegin();
    applySettings();
    receive();
    if (!ok)
        DBG("Radio not responding\n");
}

void checkRadio()
{
    static uint32_t checkedAt = 0;

    if (transmitting || millis() - checkedAt < RADIO_CHECK_MS)
        return;

    checkedAt = millis();
    if (!isRadioHealthy(channel))
    {
        DBG("Radio restart\n");
        startRadio();
    }
}

void startTransmit()
{
    settingsLock.close();
    transmit();
    digitalWrite(LED_PIN, isInvisibleMode ? LOW : HIGH);
    isTx = true;
    txStartedAt = millis();
    DBG("Transmitting...\n");
}

void stopTransmit()
{
    blinker.stop();
    receive();
    isTx = false;
    pttLocked = false;
    releasePending = false;
    DBG("Receiving...\n");
}

void saveSettings()
{
    if (!isInvisibleMode && isConfigEdited && (millis() - configLastChangeTime >= SAVE_DELAY_MS))
    {
        EEPROM.put(0, config);
        isConfigEdited = false;
        DBG("Settings saved to EEPROM\n");
    }
}

void playRogerBeep()
{
    playTone(1123, 80);
    delay(10);
    playTone(865, 80);
}