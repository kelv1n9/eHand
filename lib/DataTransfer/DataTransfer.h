#include "RF24.h"
#include <userConfig.h>
#include <util/atomic.h>

#define CSN_PIN 8
#define CE_PIN 7

#define STREAM_TIMEOUT_CHECKS 250
#define RADIO_POLL_TICKS 8
#define MESSAGE_REPEATS 20
#define MESSAGE_INTERVAL_MS 10

#define OVERSAMPLING 8
#define PWM_CLOCK 64000000UL
#define PWM_STEPS (PWM_CLOCK / SAMPLE_RATE / OVERSAMPLING)
#define LEVEL_SHIFT 6
#define LEVEL_MIDDLE ((uint16_t)(PWM_STEPS / 2) << LEVEL_SHIFT)
#define LEVEL_FADE_STEP 64
#define TONE_LEVEL 640

#define DC_SHIFT 3
#define DC_START (9930UL << DC_SHIFT)
#define HUM_SHIFT 6
#define HUM_STEP 4096
#define QUIET_CHANGE (640UL * BUFFER_SIZE)
#define QUIET_PACKETS 16

#define PIN (ANALOG_PIN >= 14) ? (ANALOG_PIN - 14) : ANALOG_PIN

RF24 radio(CE_PIN, CSN_PIN);

const uint8_t gainTable[8] = {1, 2, 3, 5, 8, 16, 32, 64};

volatile uint16_t phase = 0;
volatile uint16_t phaseStep = 1;
volatile bool beaconMode = false;
volatile uint16_t tonePhase = 0;
volatile uint16_t toneStep = 0;

volatile bool transmitting = false;
volatile bool isStreaming = false;
volatile uint8_t pauseCntr = 0;
volatile uint8_t bufCtr = 0;

volatile bool msgReady = false;
volatile uint8_t messageBuffer[BUFFER_SIZE];

volatile uint8_t intCount = 0;
volatile uint8_t buffCount = 0;
volatile bool buffEmpty[2] = {true, true};
volatile bool whichBuff = false;
uint8_t buffer[2][BUFFER_SIZE];

volatile uint8_t gain = 8;

uint16_t level = LEVEL_MIDDLE;
uint16_t target = LEVEL_MIDDLE;
int16_t slope = 0;
uint8_t levelError = 0;

uint16_t sampleSum = 0;
uint16_t sampleReady = 0;
uint8_t sampleCount = 0;
uint32_t dcLevel = DC_START;
int32_t humLevel[BUFFER_SIZE];
int16_t lastPacket[BUFFER_SIZE];
uint32_t packetChange = 0;
int16_t voiceMiddle = 0;
int16_t voiceBefore = 0;
uint8_t quietPackets = 0;

struct RadioLock
{
    uint8_t saved;

    RadioLock()
    {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            saved = TIMSK2 & (1 << OCIE2B);
            TIMSK2 &= ~(1 << OCIE2B);
        }
    }

    ~RadioLock()
    {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            TIMSK2 |= saved;
        }
    }
};

void speakerOn()
{
    pinMode(SPEAKER_PIN, OUTPUT);
    TCCR1A |= (1 << COM1A1);
}

void speakerOff()
{
    TCCR1A &= ~(1 << COM1A1);
    pinMode(SPEAKER_PIN, INPUT);
}

void stopSampling()
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        TIMSK2 = 0;
        slope = 0;
    }
}

void receive()
{
    stopSampling();
    transmitting = false;
    ADCSRA = 0;
    ADCSRB = 0;

    isStreaming = false;
    pauseCntr = 0;
    bufCtr = 0;
    intCount = 0;
    buffEmpty[0] = true;
    buffEmpty[1] = true;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        level = LEVEL_MIDDLE;
        target = LEVEL_MIDDLE;
        slope = 0;
        OCR1A = PWM_STEPS / 2;
    }
    speakerOn();

    radio.openWritingPipe(pipes[0]);
    radio.openReadingPipe(1, pipes[1]);
    radio.startListening();
    TIMSK2 = (1 << OCIE2A) | (1 << OCIE2B);
}

void transmit()
{
    stopSampling();
    speakerOff();
    radio.stopListening();
    radio.flush_tx();
    radio.openWritingPipe(pipes[1]);
    radio.openReadingPipe(1, pipes[0]);

    isStreaming = false;
    buffCount = 0;
    buffEmpty[0] = true;
    buffEmpty[1] = true;

    ADMUX = (1 << REFS0) | ((PIN) & 0x07);
    ADCSRB = 0;
    ADCSRA = (1 << ADEN) | (1 << ADPS2);
    ADCSRA |= (1 << ADSC);

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        sampleSum = 0;
        sampleCount = 0;
        sampleReady = dcLevel >> DC_SHIFT;
        transmitting = true;
    }

    TIMSK2 = (1 << OCIE2A) | (1 << OCIE2B);
}

void audioBegin()
{
    pinMode(SPEAKER_PIN, OUTPUT);

    TCKCSR |= (1 << F2XEN);
    delayMicroseconds(50);
    TCKCSR |= (1 << TC2XS1);

    ICR1 = PWM_STEPS - 1;
    OCR1A = 0;
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS10);

    for (uint16_t i = 0; i <= PWM_STEPS / 2; i++)
    {
        OCR1A = i;
        delayMicroseconds(100);
    }

    TIMSK1 = (1 << TOIE1);

    TCCR2A = (1 << WGM21);
    TCCR2B = (1 << CS21) | (1 << CS20);
    OCR2A = F_CPU / 32 / SAMPLE_RATE - 1;
    OCR2B = OCR2A / 2;
}

bool radioBegin()
{
    stopSampling();
    bool ok = radio.begin();
    radio.setAutoAck(0);
    radio.setRetries(0, 0);
    radio.setCRCLength(RF24_CRC_16);
    return ok;
}

bool isRadioHealthy(uint8_t expectedChannel)
{
    RadioLock lock;
    return radio.isChipConnected() && radio.getChannel() == expectedChannel;
}

void sendMessage(const uint8_t *packet)
{
    stopSampling();
    speakerOff();
    radio.stopListening();
    radio.openWritingPipe(pipes[1]);
    radio.flush_tx();

    for (uint8_t i = 0; i < MESSAGE_REPEATS; i++)
    {
        radio.startFastWrite(packet, BUFFER_SIZE, 1);
        delay(MESSAGE_INTERVAL_MS);
    }

    receive();
}

bool isMessage(const uint8_t *packet)
{
    return packet[0] == PROTOCOL_HEADER && packet[1] == 'S' && packet[2] == 'O' && packet[3] == 'S';
}

void storeMessage(const uint8_t *packet)
{
    for (uint8_t i = 0; i < BUFFER_SIZE; i++)
        messageBuffer[i] = packet[i];
    msgReady = true;
}

bool readMessage(uint8_t *out)
{
    bool ready = false;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        if (msgReady)
        {
            for (uint8_t i = 0; i < BUFFER_SIZE; i++)
                out[i] = messageBuffer[i];
            msgReady = false;
            ready = true;
        }
    }

    return ready;
}

uint16_t phaseStepFor(uint16_t hz)
{
    uint16_t step = (((uint32_t)hz << 16) + SAMPLE_RATE / 2) / SAMPLE_RATE;
    return step ? step : 1;
}

void setBeaconMode(bool enabled)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        beaconMode = enabled;
        phase = 0;
    }
}

void setBeaconTone(uint16_t hz)
{
    uint16_t step = phaseStepFor(hz);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        phaseStep = step;
    }
}

void playTone(uint16_t hz, uint16_t durationMs)
{
    uint16_t step = phaseStepFor(hz);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        tonePhase = 0;
        toneStep = step;
    }
    delay(durationMs);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        toneStep = 0;
    }
}

void setVolume(uint8_t volume)
{
    gain = gainTable[volume & 7];
}

void handleRadio()
{
    if (isStreaming)
    {
        uint8_t next = !whichBuff;
        if (!buffEmpty[next])
            return;

        if (radio.available())
        {
            radio.read(&buffer[next], BUFFER_SIZE);
            if (isMessage(buffer[next]))
                storeMessage(buffer[next]);
            else
                buffEmpty[next] = false;
            pauseCntr = 0;
        }
        else if (++pauseCntr > STREAM_TIMEOUT_CHECKS)
        {
            pauseCntr = 0;
            isStreaming = false;
            digitalWrite(LED_PIN, LOW);
        }
    }
    else if (radio.available())
    {
        radio.read(&buffer[0], BUFFER_SIZE);

        if (isMessage(buffer[0]))
        {
            storeMessage(buffer[0]);
        }
        else
        {
            pauseCntr = 0;
            isStreaming = true;
            digitalWrite(LED_PIN, HIGH);
        }
    }
}

void sendAudio()
{
    uint8_t next = !whichBuff;
    if (buffEmpty[next])
        return;

    radio.startFastWrite(&buffer[next], BUFFER_SIZE, 1);
    buffEmpty[next] = true;
}

static inline void setLevel(uint16_t value)
{
    level = target;
    slope = (int16_t)(value - target) / OVERSAMPLING;
    target = value;
}

static inline void playSample()
{
    if (toneStep)
    {
        tonePhase += toneStep;
        setLevel((tonePhase & 0x8000) ? LEVEL_MIDDLE + TONE_LEVEL : LEVEL_MIDDLE - TONE_LEVEL);
        return;
    }

    if (isStreaming && !buffEmpty[whichBuff])
    {
        int16_t sample = (int16_t)buffer[whichBuff][intCount] - 128;
        setLevel(LEVEL_MIDDLE + sample * gain);

        if (++intCount >= BUFFER_SIZE)
        {
            intCount = 0;
            buffEmpty[whichBuff] = true;
            whichBuff = !whichBuff;
        }
        return;
    }

    if (isStreaming)
        whichBuff = !whichBuff;

    if (target > LEVEL_MIDDLE + LEVEL_FADE_STEP)
        setLevel(target - LEVEL_FADE_STEP);
    else if (target < LEVEL_MIDDLE - LEVEL_FADE_STEP)
        setLevel(target + LEVEL_FADE_STEP);
    else
        setLevel(LEVEL_MIDDLE);
}

static inline int16_t limitTo(int32_t value, int16_t limit)
{
    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

static inline int16_t cleanVoice()
{
    dcLevel -= dcLevel >> DC_SHIFT;
    dcLevel += sampleReady;

    int16_t audio = sampleReady - (uint16_t)(dcLevel >> DC_SHIFT);
    int32_t hum = humLevel[buffCount];
    int16_t voice = limitTo((int32_t)audio - (int16_t)(hum >> HUM_SHIFT), 30000);

    int16_t change = limitTo((int32_t)audio - lastPacket[buffCount], 8000);
    lastPacket[buffCount] = audio;
    packetChange += change < 0 ? -change : change;

    if (quietPackets >= QUIET_PACKETS)
        humLevel[buffCount] = hum + limitTo(voice, HUM_STEP);

    if (buffCount == BUFFER_SIZE - 1)
    {
        if (packetChange >= QUIET_CHANGE)
            quietPackets = 0;
        else if (quietPackets < QUIET_PACKETS)
            quietPackets++;
        packetChange = 0;
    }

    int16_t around = ((int32_t)voiceBefore + voice) >> 1;
    int32_t bright = voiceMiddle + (((int32_t)voiceMiddle - around) >> 1);
    voiceBefore = voiceMiddle;
    voiceMiddle = voice;

    return limitTo((bright * 3 + 128) >> 8, 127);
}

static inline void captureSample()
{
    uint8_t value;

    if (beaconMode)
    {
        phase += phaseStep;
        value = (phase & 0x8000) ? 255 : 0;
    }
    else
    {
        value = cleanVoice() + 128;
    }

    buffer[whichBuff][buffCount] = value;

    if (++buffCount >= BUFFER_SIZE)
    {
        buffCount = 0;
        buffEmpty[whichBuff] = false;
        whichBuff = !whichBuff;
    }
}

ISR(TIMER1_OVF_vect)
{
    if (transmitting)
    {
        sampleSum += ADC;
        ADCSRA |= (1 << ADSC);
        if (++sampleCount >= OVERSAMPLING)
        {
            sampleReady = sampleSum;
            sampleSum = 0;
            sampleCount = 0;
        }
    }
    else
    {
        level += slope;
        uint16_t value = level + levelError;
        levelError = value & ((1 << LEVEL_SHIFT) - 1);
        OCR1A = value >> LEVEL_SHIFT;
    }
}

ISR(TIMER2_COMPA_vect)
{
    if (transmitting)
        captureSample();
    else
        playSample();
}

ISR(TIMER2_COMPB_vect)
{
    if (!transmitting && ++bufCtr < RADIO_POLL_TICKS)
        return;
    bufCtr = 0;

    TIMSK2 &= ~(1 << OCIE2B);
    sei();
    if (transmitting)
        sendAudio();
    else
        handleRadio();
    cli();
    TIMSK2 |= (1 << OCIE2B);
}
