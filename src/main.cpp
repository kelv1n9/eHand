#include "functions.h"

void setup()
{
#ifdef DEBUG_eHand
  Serial.begin(9600);
  printf_begin();
  delay(1000);
  DBG("Name: %s\n", NAME);
  DBG("Version: %s\n\n", VERSION);
#endif
  audioBegin();
  loadSettings();
  bool linkReset = resetLinkSettings();
  startRadio();
  blinker.begin();

  uint16_t volts = vcc.Read_Volts() * 1000;
  DBG("Battery: %u mV\n", volts);

  if (linkReset)
  {
    blinker.startEx(5, 150, 150, 0, 1000, false);
    while (millis() < RESET_WAIT_MS && (blinker.active() || digitalRead(PTT_BUTTON_PIN) == LOW))
      blinker.tick();
  }
  else if (volts > MID_BATT_VOLT)
    blinker.startEx(1, 100, 100, 0, 2000, false);
  else if (volts > LOW_BATT_VOLT)
    blinker.startEx(2, 100, 100, 0, 2000, false);
  else
    blinker.startEx(3, 100, 100, 0, 2000, false);
}

void loop()
{
  encoder.tick();
  PTT.tick();
  checkRadio();

  if (beacon.enabled || parrot.enabled || scanner.enabled)
  {
    settingsLock.ignoreHold = true;
    settingsLock.holding = false;
  }

  if (beacon.enabled)
  {
    if (encoder.hold())
    {
      beacon.exit();
      return;
    }

    if (encoder.turn())
    {
      int period = beaconPeriod + BEACON_ON_MS * encoder.dir();
      if (period <= BEACON_ON_MS)
        period = BEACON_ON_MS;
      if (period >= BEACON_PERIOD_MAX_MS)
        period = BEACON_PERIOD_MAX_MS;

      beaconPeriod = period;
    }

    beacon.tick();
    blinker.tick();
    return;
  }
  else if (parrot.enabled)
  {
    if (encoder.hold())
    {
      parrot.toggle();
      return;
    }
    parrot.tick();
    blinker.tick();
    return;
  }
  else if (scanner.enabled)
  {
    if (encoder.hold())
    {
      scanner.exit();
      return;
    }
    scanner.tick();
    blinker.tick();
    return;
  }

  settingsLock.tick();

  // Power toggle when encoder turned while PTT held
  if (PTT.pressing() && encoder.turn())
  {
    if (blinker.active())
      blinker.stop();
    int idx = (int)txPowerIdx + (encoder.dir() > 0 ? 1 : -1);
    if (idx < 0)
      idx = 3;
    if (idx > 3)
      idx = 0;
    config.txPowerIdx = txPowerIdx = (uint8_t)idx;
    applyTxPower();
    markConfigEdited();
    blinker.startEx(txPowerIdx + 1, 200, 200, 200, 200, true);
  }
  else if (!PTT.pressing() && encoder.turn())
  {
    // Channel toggle when encoder pressed and turned
    if (encoder.pressing() && !isTx && !settingsLock.opened)
    {
      settingsLock.refuse();
    }
    else if (encoder.pressing() && !isTx)
    {
      settingsLock.touch();
      int newIndex = (int)channelIdx + encoder.dir();

      if (newIndex < 0)
        newIndex = CHANNEL_COUNT - 1;
      if (newIndex >= (int)CHANNEL_COUNT)
        newIndex = 0;

      channelIdx = (uint8_t)newIndex;
      config.channel = channel = channels[channelIdx];
      applyChannel();
      markConfigEdited();
      blinker.startEx(channelIdx + 1, 200, 200, 200, 200, isStreaming);
    }
    // Volume toggle when encoder turned
    else if (!isTx)
    {
      int new_volume = (int)volume + encoder.dir();
      if (new_volume < 0)
        new_volume = 0;
      if (new_volume > maxVolume)
        new_volume = maxVolume;

      if (new_volume != volume)
      {
        config.volume = volume = (uint8_t)new_volume;
        applyVolume();
        markConfigEdited();
        blinker.startEx(1, 20, 20, 0, 200, isStreaming);
      }
    }
  }

  if (PTT.pressing() && encoder.hasClicks())
  {
    pttLocked = true;
    DBG("PTT Locked\n");
  }

  if (PTT.hasClicks() && encoder.pressing())
  {
    uint8_t nClicks = PTT.getClicks();

    if (nClicks == 3)
    {
      DBG("Sending SOS...\n");
      uint8_t packet[BUFFER_SIZE] = {0};
      packet[0] = PROTOCOL_HEADER;
      packet[1] = 'S';
      packet[2] = 'O';
      packet[3] = 'S';
      sendMessage(packet);
      blinker.startEx(1, 200, 200, 0, 0, false);
    }
  }

  if (readMessage(receivedPacket))
  {
    if (receivedPacket[0] == PROTOCOL_HEADER)
    {
      if (receivedPacket[1] == 'S' && receivedPacket[2] == 'O' && receivedPacket[3] == 'S')
      {
        DBG("SOS Received\n");
        if (!SOS.active)
          SOS.start();
      }
    }
  }

  if (!PTT.pressing() && !isTx && encoder.hasClicks())
  {
    uint8_t nClicks = encoder.getClicks();

    // Rate toggle
    if (nClicks == 1 && !settingsLock.opened)
    {
      blinker.startEx(channelIdx + 1, 200, 200, 200, 200, false);
    }
    else if (nClicks == 1)
    {
      settingsLock.touch();
      dataRateIdx = (dataRateIdx + 1) % 3;
      config.dataRateIdx = dataRateIdx;
      applyDataRate();
      markConfigEdited();
      blinker.startEx(dataRateIdx + 1, 200, 200, 200, 200, false);
    }
    // Scanner mode
    else if (nClicks == 2 && !settingsLock.opened)
    {
      settingsLock.refuse();
    }
    else if (nClicks == 2 && !scanner.enabled)
    {
      settingsLock.close();
      scanner.enter();
      return;
    }
    // Roger Beep
    else if (nClicks == 3)
    {
      rogerEnabled = !rogerEnabled;
      config.rogerEnabled = rogerEnabled ? 1 : 0;
      markConfigEdited();
      blinker.startEx(rogerEnabled ? 1 : 2, 120, 120, 0, 0, false);
      DBG("Roger beep: %s\n", rogerEnabled ? "ON" : "OFF");
    }
    // Beacon mode
    else if (nClicks == 4 && !beacon.enabled)
    {
      settingsLock.close();
      beacon.enter();
      return;
    }
    // Parrot mode
    else if (nClicks == 5 && !parrot.enabled)
    {
      settingsLock.close();
      parrot.toggle();
      return;
    }
  }

  // Start Transmitting while PTT hold
  if (PTT.press() && !encoder.pressing())
  {
    // Transmit if not receiving
    if (!isStreaming && !isTx && !pttLocked)
    {
      startTransmit();
    }
    else if (pttLocked)
    {
      pttLocked = false;
      DBG("PTT Lock released\n");
      if (isTx)
        stopTransmit();
    }
  }

  if (PTT.release() && isTx && !pttLocked)
  {
    releasePending = true;
    releaseAt = millis();
  }

  if (releasePending && isTx && !pttLocked)
  {
    if (millis() - releaseAt >= PTT_RELEASE_MS && !PTT.pressing())
    {
      stopTransmit();
    }
    else if (PTT.pressing())
    {
      releasePending = false;
    }
  }

  if (isTx && millis() - txStartedAt >= TX_LIMIT_MS)
  {
    stopTransmit();
    playTone(400, 300);
  }

  // Blink LED when radio is waiting
  if (millis() >= nextBlinkAt && !blinker.active() && !isTx && !isStreaming)
  {
    bool isLow = isLowBattery();
    blinker.startEx(isLow ? 2 : 1, 100, 100, 200, 0, false);
    nextBlinkAt = millis() + LED_BLINK_MS;
  }

  // Roger beep
  if (rogerEnabled && prevStreaming && !isStreaming && !rogerLock)
  {
    rogerLock = true;
    playRogerBeep();
  }
  if (!prevStreaming && isStreaming)
  {
    rogerLock = false;
  }
  prevStreaming = isStreaming;

  SOS.tick();
  blinker.tick();
  saveSettings();
}
