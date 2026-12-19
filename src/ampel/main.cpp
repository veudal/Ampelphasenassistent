#include <Arduino.h>
#include <Messages.h>
#include <RFM69.h>
#include <UTFT.h>

#define GREEN_PIN PA8
#define YELLOW_PIN PA9
#define RED_PIN PA10

#define POTENTIOMETER_PIN PB0

RFM69 radio(PA4, PA3);
UTFT lcd(ILI9325D_16, PD11, PD5, PD7, PC1);
SignalPhase phase = RED;

const int NODE_ID = 1;
const int NETWORK_ID = 255;
const short POWER_LEVEL = 30;

const int STATION_ID = 1001;
const int REGION_ID = 0;
const int INTERSECTION_ID = 1;
const int REVISION = 1;
const int SIGNAL_GROUP_ID = 1;

const int LANE_WIDTH_CM = 350;
const float REF_LATITUDE = 0.0;
const float REF_LONGITUDE = 0.0;

int sendIntervalMs = 100;
unsigned long lastSpat = 0;

int height;
int width;
int lastAngle = -1;

bool lights[3]; // 0 = green, 1 = yellow, 2 = red

unsigned long getPhaseDuration() {
  switch (phase) {
  case RED:
    return 6000;
  case RED_YELLOW:
    return 1500; // Hardware limit: no phase can be shorter than ~1.25 s
  case YELLOW:
    return 3000;
  case GREEN:
    return 6000;
  }
  return 0;
}

Lane makeLane(int laneId, int laneDirection, int maneuver, int xCm, int yCm,
              int connectsToLane, int signalGroupId) {
  Lane lane;
  lane.laneId = laneId;
  lane.direction = laneDirection;
  lane.maneuver = maneuver;
  lane.positionXCm = xCm;
  lane.positionYCm = yCm;
  lane.connectsToLane = connectsToLane;
  lane.signalGroupId = signalGroupId;
  return lane;
}

void broadcastMapMessage() {
  MapMessage map;
  map.protocolVersion = PROTOCOL_VERSION;
  map.messageType = MESSAGE_MAP;
  map.stationId = STATION_ID;
  map.regionId = REGION_ID;
  map.intersectionId = INTERSECTION_ID;
  map.revision = REVISION;
  map.refLatitude = REF_LATITUDE;
  map.refLongitude = REF_LONGITUDE;
  map.laneWidthCm = LANE_WIDTH_CM;
  map.laneCount = 2;

  map.lanes[0] = makeLane(1, LANE_INGRESS, MANEUVER_STRAIGHT, -30, 200, 2,
                          SIGNAL_GROUP_ID);
  map.lanes[1] = makeLane(2, LANE_INGRESS, MANEUVER_STRAIGHT, 30, -200, 1,
                          SIGNAL_GROUP_ID);
  radio.send(RF69_BROADCAST_ADDR, &map, sizeof(MapMessage));
}

void broadcastSpatMessage(unsigned long timeRemainingMs) {
  SpatMessage spat;
  spat.protocolVersion = PROTOCOL_VERSION;
  spat.messageType = MESSAGE_SPAT;
  spat.stationId = STATION_ID;
  spat.regionId = REGION_ID;
  spat.intersectionId = INTERSECTION_ID;
  spat.revision = REVISION;
  spat.timeStampMs = millis();
  spat.signalGroupId = SIGNAL_GROUP_ID;
  spat.phase = phase;
  spat.phaseEndsAt = millis() + timeRemainingMs;

  radio.send(RF69_BROADCAST_ADDR, &spat, sizeof(SpatMessage));
}

void setActiveLights() {
  lights[0] = phase == GREEN;
  lights[1] = phase == YELLOW || phase == RED_YELLOW;
  lights[2] = phase == RED || phase == RED_YELLOW;
}

void initTrafficLight() {
  width = lcd.getDisplayXSize();
  height = lcd.getDisplayYSize();

  // Background
  lcd.setColor(255, 255, 255);
  lcd.fillRect(0, 0, width - 1, height - 1);

  // Traffic Light
  lcd.setColor(0, 0, 0);
  lcd.fillRoundRect(5, 65, width - 5, height - 65);
}

void setPhysicalLights() {
  digitalWrite(RED_PIN, lights[2]);
  digitalWrite(YELLOW_PIN, lights[1]);
  digitalWrite(GREEN_PIN, lights[0]);
}

const int lightX[3] = {55, 160, 265};
const int colors[3][3] = {{0, 255, 0}, {255, 255, 0}, {255, 0, 0}};

void drawPhaseStart() {
  for (int i = 0; i < 3; i++) {
    int dim = lights[i] ? 1 : 10;
    lcd.setColor(colors[i][0] / dim, colors[i][1] / dim, colors[i][2] / dim);
    lcd.fillCircle(lightX[i], height / 2, 40);
  }
}

void drawLights(unsigned long elapsed, unsigned long duration) {
  const int angle = min(360UL, elapsed * 360UL / duration);
  if (angle == lastAngle)
    return;

  float step = 0.25f;
  if (phase == RED_YELLOW) {
    step = 0.5f; // Reduce steps for the short phase, so that it doesnt delay
  }
  for (float a = lastAngle; a <= angle; a += step) {
    int dx = lroundf(36 * cosf(a * DEG_TO_RAD));
    int dy = lroundf(36 * sinf(a * DEG_TO_RAD));
    for (int i = 0; i < 3; i++) {
      if (!lights[i])
        continue;
      lcd.setColor(colors[i][0] / 10, colors[i][1] / 10, colors[i][2] / 10);
      lcd.drawLine(lightX[i], height / 2, lightX[i] + dx, height / 2 + dy);
    }
  }
  lastAngle = angle;
}

extern uint8_t SmallFont[];   // top of file, after the includes

unsigned long lastDebug = 0;

void drawDebug() {
  if (millis() - lastDebug < 200) return;   // don't slow down the loop
  lastDebug = millis();
  lcd.setFont(SmallFont);
  lcd.setBackColor(255, 255, 255);          // white background behind the text
  lcd.setColor(0, 0, 0);                    // black text
  lcd.print("SendIntervalMs:      ", 10, 10);
  lcd.printNumI(sendIntervalMs, 80, 30);
}

void applyPhase() {
  setActiveLights();
  setPhysicalLights();
  lastAngle = 0;
  drawPhaseStart();

  unsigned long start = millis();
  unsigned long duration = getPhaseDuration();
  unsigned long lastMapBroadcast = 0;

  while (millis() - start < duration) {
    unsigned long now = millis();
    unsigned long elapsed = now - start;

    sendIntervalMs = analogRead(POTENTIOMETER_PIN) * 4 + 10;
    drawDebug();
    drawLights(elapsed, duration);

    if (now - lastSpat >= (unsigned long)sendIntervalMs) {
      broadcastSpatMessage(duration - elapsed);
      lastSpat = now;
    }

    if (lastMapBroadcast == 0 || millis() - lastMapBroadcast >= 1000) {
      // receiver needs a gap, skipped in RED_YELLOW to keep drawing smooth
      if (phase != RED_YELLOW)
        delay(100);
      broadcastMapMessage();
      lastMapBroadcast = millis();
    }
  }
}

SignalPhase getNextPhase() {
  switch (phase) {
  case RED:
    return RED_YELLOW;
  case RED_YELLOW:
    return GREEN;
  case GREEN:
    return YELLOW;
  case YELLOW:
    return RED;
  }
  return RED;
}

void setup() {
  // Antenna length: (299,792,458 / (868 * 10^6) / 4 = 0,0863m = 8,63cm
  radio.initialize(RF69_868MHZ, NODE_ID, NETWORK_ID); // node id, network id
  radio.setPowerLevel(POWER_LEVEL);                   // low power for safety
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(YELLOW_PIN, OUTPUT);
  pinMode(RED_PIN, OUTPUT);
  pinMode(POTENTIOMETER_PIN, INPUT);

  lcd.InitLCD();
  initTrafficLight();
}

void loop() {
  applyPhase();
  phase = getNextPhase();
}