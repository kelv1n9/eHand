#include "RF24.h"
#include <userConfig.h>
#include <util/atomic.h>

#define CSN_PIN 8
#define CE_PIN 7

#define STREAM_TIMEOUT_CHECKS 250
#define RADIO_POLL_TICKS 8
#define PACKET_TYPE_MASK 0xC0
#define PACKET_SEQ_MASK 0x3F
#define PACKET_AUDIO 0x40
#define PACKET_MESSAGE 0x80
#define PACKET_END 0xC0
#define PACKET_SAMPLES (BUFFER_SIZE - 1)
#define END_REPEATS 5
#define END_INTERVAL_MS 3

#define RING_SLOTS 16
#define RING_START 6
#define RING_TOLERANCE 2
#define CONCEAL_PACKETS 4
#define CONCEAL_START 3
#define SLOT_EMPTY 0
#define SLOT_REAL 1
#define SLOT_GUESSED 2
#define PITCH_MIN 32
#define PITCH_MAX 128
#define PITCH_WINDOW 32
#define HISTORY_PACKETS 6
#define HISTORY_SAMPLES (HISTORY_PACKETS * PACKET_SAMPLES)
#define JOINT_SAMPLES 8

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
#define QUIET_CHANGE (640UL * PACKET_SAMPLES)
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

volatile uint8_t buffCount = 0;
volatile bool buffEmpty[2] = {true, true};
volatile bool whichBuff = false;
uint8_t buffer[2][BUFFER_SIZE];
uint8_t sendSeq = 0;

uint8_t ring[RING_SLOTS][PACKET_SAMPLES];
volatile uint8_t ringState[RING_SLOTS];
volatile bool playing = false;
volatile bool streamEnded = false;
volatile uint8_t playSeq = 0;
volatile uint8_t newestSeq = 0;
volatile uint8_t endSeq = 0;
volatile uint8_t waitedPackets = 0;
uint8_t playSlot = 0;
uint8_t playCount = 0;
uint8_t playLength = 0;
volatile uint8_t lostPackets = 0;
bool playSilence = false;

volatile uint8_t gain = 8;

uint16_t level = LEVEL_MIDDLE;
uint16_t target = LEVEL_MIDDLE;
int16_t slope = 0;
uint8_t levelError = 0;

uint16_t sampleSum = 0;
uint16_t sampleReady = 0;
uint8_t sampleCount = 0;
uint32_t dcLevel = DC_START;
int32_t humLevel[PACKET_SAMPLES];
int16_t lastPacket[PACKET_SAMPLES];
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

void resetPlayback(uint8_t seq)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        for (uint8_t i = 0; i < RING_SLOTS; i++)
            ringState[i] = SLOT_EMPTY;
        playing = false;
        streamEnded = false;
        playSeq = seq;
        newestSeq = seq;
        waitedPackets = 0;
        playCount = 0;
        playLength = 0;
        lostPackets = CONCEAL_PACKETS;
        playSilence = false;
    }
}

void sendEnd()
{
    uint8_t packet[BUFFER_SIZE] = {0};
    packet[0] = PACKET_END | sendSeq;

    for (uint8_t i = 0; i < END_REPEATS; i++)
    {
        radio.startFastWrite(packet, BUFFER_SIZE, 1);
        delay(END_INTERVAL_MS);
    }
}

void receive()
{
    stopSampling();
    if (transmitting)
        sendEnd();
    transmitting = false;
    ADCSRA = 0;
    ADCSRB = 0;

    isStreaming = false;
    pauseCntr = 0;
    bufCtr = 0;
    resetPlayback(0);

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

void stopStream()
{
    isStreaming = false;
    playing = false;
    pauseCntr = 0;
    digitalWrite(LED_PIN, LOW);
}

void acceptAudio(uint8_t seq, const uint8_t *samples)
{
    if (!isStreaming)
    {
        resetPlayback(seq);
        isStreaming = true;
        digitalWrite(LED_PIN, HIGH);
    }

    uint8_t ahead = (seq - playSeq) & PACKET_SEQ_MASK;
    if (ahead > PACKET_SEQ_MASK - RING_SLOTS)
        return;
    if (ahead >= RING_SLOTS)
    {
        resetPlayback(seq);
        ahead = 0;
    }

    uint8_t slot = seq % RING_SLOTS;
    memcpy(ring[slot], samples, PACKET_SAMPLES);
    ringState[slot] = SLOT_REAL;

    if (((seq - newestSeq) & PACKET_SEQ_MASK) < RING_SLOTS)
        newestSeq = seq;
    if (ahead >= RING_START - 1)
        playing = true;
}

void handlePacket(const uint8_t *packet)
{
    uint8_t type = packet[0] & PACKET_TYPE_MASK;
    uint8_t seq = packet[0] & PACKET_SEQ_MASK;

    if (type == PACKET_AUDIO)
    {
        acceptAudio(seq, packet + 1);
    }
    else if (type == PACKET_END && isStreaming)
    {
        endSeq = seq;
        streamEnded = true;
        playing = true;
    }
    else if (type == PACKET_MESSAGE && isMessage(packet))
    {
        storeMessage(packet);
    }
}

uint16_t pitchDifference(const uint8_t *recent, uint8_t lag)
{
    const uint8_t *past = recent - lag;
    uint16_t difference = 0;

    for (uint8_t i = 0; i < PITCH_WINDOW; i += 2)
    {
        uint8_t a = recent[i];
        uint8_t b = past[i];
        difference += a > b ? a - b : b - a;
    }

    return difference;
}

uint8_t findPitch(const uint8_t *history)
{
    const uint8_t *recent = history + HISTORY_SAMPLES - PITCH_WINDOW;
    uint16_t best = 0xFFFF;
    uint8_t pitch = PITCH_MIN;

    for (uint8_t lag = PITCH_MIN; lag <= PITCH_MAX; lag += 2)
    {
        uint16_t difference = pitchDifference(recent, lag);
        if (difference < best)
        {
            best = difference;
            pitch = lag;
        }
    }

    uint8_t coarse = pitch;
    if (coarse > PITCH_MIN && pitchDifference(recent, coarse - 1) < best)
    {
        best = pitchDifference(recent, coarse - 1);
        pitch = coarse - 1;
    }
    if (pitchDifference(recent, coarse + 1) < best)
        pitch = coarse + 1;

    return pitch;
}

void guessPacket(uint8_t seq)
{
    uint8_t slot = seq % RING_SLOTS;

    if (lostPackets >= CONCEAL_PACKETS)
    {
        memset(ring[slot], 128, PACKET_SAMPLES);
        return;
    }

    uint8_t history[HISTORY_SAMPLES];
    for (uint8_t i = 0; i < HISTORY_PACKETS; i++)
        memcpy(history + i * PACKET_SAMPLES, ring[(uint8_t)(seq - HISTORY_PACKETS + i) % RING_SLOTS], PACKET_SAMPLES);

    const uint8_t *source = history + HISTORY_SAMPLES - findPitch(history);
    uint8_t scale = lostPackets ? CONCEAL_PACKETS - lostPackets : CONCEAL_PACKETS;
    int16_t guess[PACKET_SAMPLES + 1];
    for (uint8_t i = 0; i <= PACKET_SAMPLES; i++)
        guess[i] = ((int16_t)source[i] - 128) * scale / CONCEAL_PACKETS;

    int16_t jump = 0;
    uint8_t next = (uint8_t)(seq + 1) % RING_SLOTS;
    if (ringState[next] == SLOT_REAL)
        jump = (int16_t)ring[next][0] - 128 - guess[PACKET_SAMPLES];

    for (uint8_t i = 0; i < PACKET_SAMPLES; i++)
    {
        int16_t value = guess[i];
        if (i >= PACKET_SAMPLES - JOINT_SAMPLES)
            value += jump * (i + 1 - (PACKET_SAMPLES - JOINT_SAMPLES)) / (JOINT_SAMPLES + 1);
        value += 128;
        ring[slot][i] = value < 0 ? 0 : value > 255 ? 255 : value;
    }
}

void fillGap()
{
    uint8_t seq = playSeq;
    uint8_t slot = seq % RING_SLOTS;

    if (!playing || playCount < CONCEAL_START || ringState[slot] != SLOT_EMPTY)
        return;
    if (streamEnded && seq == endSeq)
        return;

    guessPacket(seq);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        if (playSeq == seq && ringState[slot] == SLOT_EMPTY)
        {
            ringState[slot] = SLOT_GUESSED;
            if (lostPackets < CONCEAL_PACKETS)
                lostPackets++;
        }
    }
}

void handleRadio()
{
    uint8_t packet[BUFFER_SIZE];
    bool received = false;

    for (uint8_t i = 0; i < 3 && radio.available(); i++)
    {
        radio.read(packet, BUFFER_SIZE);
        handlePacket(packet);
        received = true;
    }

    if (received)
        pauseCntr = 0;
    else if (isStreaming && ++pauseCntr > STREAM_TIMEOUT_CHECKS)
        stopStream();

    fillGap();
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

static inline bool nextPacket()
{
    playCount = 0;

    if (streamEnded && playSeq == endSeq)
    {
        stopStream();
        return false;
    }

    uint8_t slot = playSeq % RING_SLOTS;
    uint8_t state = ringState[slot];
    ringState[slot] = SLOT_EMPTY;
    playSilence = state == SLOT_EMPTY;
    playSlot = slot;
    if (state == SLOT_REAL)
        lostPackets = 0;

    int8_t stored = (newestSeq - playSeq) & PACKET_SEQ_MASK;
    if (stored > PACKET_SEQ_MASK / 2)
        stored -= PACKET_SEQ_MASK + 1;
    playSeq = (playSeq + 1) & PACKET_SEQ_MASK;

    playLength = PACKET_SAMPLES;
    if (!streamEnded && state == SLOT_REAL)
    {
        if (stored > RING_START - 1 + RING_TOLERANCE)
            playLength--;
        else if (stored < RING_START - 1 - RING_TOLERANCE)
            playLength++;
    }
    return true;
}

static inline void playSample()
{
    if (toneStep)
    {
        tonePhase += toneStep;
        setLevel((tonePhase & 0x8000) ? LEVEL_MIDDLE + TONE_LEVEL : LEVEL_MIDDLE - TONE_LEVEL);
        return;
    }

    if (isStreaming && !playing && ++playCount >= PACKET_SAMPLES)
    {
        playCount = 0;
        if (++waitedPackets >= RING_START)
        {
            playLength = 0;
            playing = true;
        }
    }

    if (playing && (playCount < playLength || nextPacket()))
    {
        uint8_t i = playCount < PACKET_SAMPLES ? playCount : PACKET_SAMPLES - 1;
        playCount++;
        if (!playSilence)
        {
            int16_t sample = (int16_t)ring[playSlot][i] - 128;
            setLevel(LEVEL_MIDDLE + sample * gain);
            return;
        }
    }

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

    if (buffCount == PACKET_SAMPLES - 1)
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

    buffer[whichBuff][buffCount + 1] = value;

    if (++buffCount >= PACKET_SAMPLES)
    {
        buffCount = 0;
        buffer[whichBuff][0] = PACKET_AUDIO | sendSeq;
        sendSeq = (sendSeq + 1) & PACKET_SEQ_MASK;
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
