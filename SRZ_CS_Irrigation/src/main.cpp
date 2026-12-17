#include <Arduino.h>
#include <Wire.h>
#include <DHT.h>
#include <Adafruit_BMP280.h>
#include <BH1750.h>
#include <SPI.h>
#include <RadioLib.h>
#include <Adafruit_MLX90614.h>

/*-----------------Debug Options---------------------*/
#define DEBUG_NPK_RAW 0

/*-----------------LoRa radio settings---------------------*/
// Must match the gateway exactly. Copy these from your old srz_config.h
// if your values were different.
#define LORA_FREQ_MHZ 433.0
#define LORA_BW_KHZ 125.0
#define LORA_SF 9
#define LORA_CR 7 // 4/7
#define LORA_SYNC 0x12
#define LORA_TX_POWER 17 // dBm
#define LORA_PREAMBLE 8
#define LORA_MAX_PACKET 255

/*-----------------Timing---------------------*/
#define DATA_INTERVAL_MS 30000UL // one reading every 60 s

/*-----------------DHT22---------------------*/
#define DHTPIN 4
#define DHTTYPE DHT22
DHT dht(DHTPIN, DHTTYPE);

/*-----------------I2C---------------------*/
#define SDA_PIN 21
#define SCL_PIN 22

/*-----------------BMP280---------------------*/
Adafruit_BMP280 bmp;
bool bmpFound = false;

/*-----------------BH1750---------------------*/
BH1750 lightSaber;
bool bh1750Found = false;

/*-----------------MLX90614---------------------*/
Adafruit_MLX90614 mlx;
bool mlxFound = false;

/*-----------------Capacitive Soil Moisture---------------------*/
#define SM20_PIN 35 // 20 cm sensor
#define SM30_PIN 34 // 30 cm sensor
#define SM_SAMPLES 30

// Calibration: raw ADC in air (dry) and in water (wet).
#define SM20_DRY 3330
#define SM20_WET 1320
#define SM30_DRY 3330
#define SM30_WET 1320

/*-----------------8-in-1 NPK (RS485 aka Modbus module)---------------------*/
#define NPK_RXD 16 // ESP32 RX  <- RS485-TTL module TXD
#define NPK_TXD 17 // ESP32 TX  -> RS485-TTL module RXD
#define NPK_SENSOR_ID 0x01
#define NPK_BAUD 9600
#define NPK_NUM_REGS 8
#define NPK_RESPONSE_LEN (5 + 2 * NPK_NUM_REGS) // addr + func + count + data + CRC(2) = 21
#define NPK_TIMEOUT_MS 1000

HardwareSerial RS485Serial(2);

struct SoilData
{
  bool valid;
  float temperature; // °C
  float moisture;    // %
  float salinity;    // ppt (need to verify)
  float ec;          // µS/cm
  float ph;
  float nitrogen;   // mg/kg
  float phosphorus; // mg/kg
  float potassium;  // mg/kg
};

/*-----------------LoRa SX1278 pins---------------------*/
#define LoRa_RST 14
#define LoRa_DIO0 15
#define LORA_SCK 18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_NSS 5

SX1278 radio = new Module(LORA_NSS, LoRa_DIO0, LoRa_RST, RADIOLIB_NC,
                          SPI, SPISettings(2000000, MSBFIRST, SPI_MODE0));

/*-----------------State-----------------------*/
unsigned long previousMillis = 0;
uint32_t packetId = 0;

/*==================================================================*/
/*                          SENSOR CODE                              */
/*==================================================================*/

/*----------------------------------Modbus helpers-----------------------*/
uint16_t modbusCRC(const uint8_t *buffer, uint8_t length)
{
  uint16_t crc = 0xFFFF;
  for (uint8_t pos = 0; pos < length; pos++)
  {
    crc ^= buffer[pos];
    for (uint8_t i = 0; i < 8; i++)
    {
      if (crc & 0x0001)
      {
        crc >>= 1;
        crc ^= 0xA001;
      }
      else
      {
        crc >>= 1;
      }
    }
  }
  return crc;
}

void printHexByte(uint8_t value)
{
  if (value < 0x10)
    Serial.print("0");
  Serial.print(value, HEX);
}

// Reads 8 holding registers starting at 0x0000. Returns true on valid frame.
bool readNPKRegisters(uint16_t registers[NPK_NUM_REGS])
{
  uint8_t request[8];
  request[0] = NPK_SENSOR_ID;
  request[1] = 0x03; // Read Holding Registers
  request[2] = 0x00; // Start address HIGH
  request[3] = 0x00; // Start address LOW
  request[4] = 0x00; // Quantity HIGH
  request[5] = NPK_NUM_REGS;

  uint16_t crc = modbusCRC(request, 6);
  request[6] = crc & 0xFF; // CRC LOW first
  request[7] = (crc >> 8) & 0xFF;

  // Clear any stale bytes
  while (RS485Serial.available())
    RS485Serial.read();

  RS485Serial.write(request, sizeof(request));
  RS485Serial.flush();

  uint8_t response[32];
  uint8_t responseLength = 0;
  unsigned long startTime = millis();

  while (millis() - startTime < NPK_TIMEOUT_MS)
  {
    while (RS485Serial.available())
    {
      uint8_t b = RS485Serial.read();
      if (responseLength < sizeof(response))
        response[responseLength++] = b;
    }
    if (responseLength >= NPK_RESPONSE_LEN)
      break;
    delay(1);
  }

#if DEBUG_NPK_RAW
  Serial.print(" NPK RX HEX: ");
  for (uint8_t i = 0; i < responseLength; i++)
  {
    printHexByte(response[i]);
    Serial.print(" ");
  }
  Serial.println();
#endif

  if (responseLength != NPK_RESPONSE_LEN)
  {
    Serial.print(" [NPK] Invalid response length: ");
    Serial.println(responseLength);
    return false;
  }
  if (response[0] != NPK_SENSOR_ID)
  {
    Serial.println(" [NPK] Wrong sensor ID");
    return false;
  }
  if (response[1] != 0x03)
  {
    Serial.println(" [NPK] Wrong function code");
    return false;
  }
  if (response[2] != 2 * NPK_NUM_REGS)
  {
    Serial.println(" [NPK] Wrong byte count");
    return false;
  }

  uint16_t receivedCRC = response[NPK_RESPONSE_LEN - 2] |
                         ((uint16_t)response[NPK_RESPONSE_LEN - 1] << 8);
  uint16_t calculatedCRC = modbusCRC(response, NPK_RESPONSE_LEN - 2);

  if (receivedCRC != calculatedCRC)
  {
    Serial.print(" [NPK] CRC invalid. Received 0x");
    Serial.print(receivedCRC, HEX);
    Serial.print(", calculated 0x");
    Serial.println(calculatedCRC, HEX);
    return false;
  }

  for (uint8_t i = 0; i < NPK_NUM_REGS; i++)
  {
    registers[i] = ((uint16_t)response[3 + i * 2] << 8) | response[4 + i * 2];
  }

#if DEBUG_NPK_RAW
  for (uint8_t i = 0; i < NPK_NUM_REGS; i++)
  {
    Serial.printf(" R%u = %u (0x%04X)\n", i, registers[i], registers[i]);
  }
#endif

  return true;
}

// Register map:
// R0 = Temperature / 10 (signed), R1 = Moisture / 10, R2 = Salinity,
// R3 = EC, R4 = pH / 100, R5 = N, R6 = P, R7 = K
SoilData readSoilSensor()
{
  SoilData s;
  uint16_t r[NPK_NUM_REGS];

  s.valid = readNPKRegisters(r);
  if (!s.valid)
  {
    s.temperature = s.moisture = s.salinity = s.ec = s.ph = NAN;
    s.nitrogen = s.phosphorus = s.potassium = NAN;
    return s;
  }

  s.temperature = (int16_t)r[0] / 10.0; // signed: handles sub-zero soil temps
  s.moisture = r[1] / 10.0;
  s.salinity = r[2];
  s.ec = r[3];
  s.ph = r[4] / 100.0;
  s.nitrogen = r[5];
  s.phosphorus = r[6];
  s.potassium = r[7];
  return s;
}

/*-----------------------------Packet Helpers-----------------------------*/
void printValue(const char *label, float value, uint8_t decimals, const char *unit)
{
  Serial.print(label);
  if (isnan(value))
  {
    Serial.println("FAILED");
  }
  else
  {
    Serial.print(value, decimals);
    Serial.println(unit);
  }
}

void addField(String &pkt, const char *key, float value, uint8_t decimals)
{
  if (pkt.length() > 0)
    pkt += ',';
  pkt += key;
  pkt += ':';
  if (isnan(value))
    pkt += "nan";
  else
    pkt += String(value, (unsigned int)decimals);
}

/*-----------------------------Soil Moisture Helpers-----------------------------*/
int readADCAvg(uint8_t pin)
{
  uint32_t sum = 0;
  for (uint8_t i = 0; i < SM_SAMPLES; i++)
  {
    sum += analogRead(pin);
    delay(2);
  }
  return sum / SM_SAMPLES;
}

float rawToMoisture(int raw, int dry, int wet)
{
  float pct = (float)(dry - raw) * 100.0 / (dry - wet);
  return constrain(pct, 0.0, 100.0);
}

void setupADC()
{
  analogReadResolution(12); // 0 - 4095
  analogSetPinAttenuation(SM20_PIN, ADC_11db);
  analogSetPinAttenuation(SM30_PIN, ADC_11db);
}

/*-----------------------------I2C Sensor Init-----------------------------*/
void initI2CSensors()
{
  if (!bmpFound)
  {
    for (uint8_t i = 0; i < 3 && !bmpFound; i++)
    {
      if (bmp.begin(0x76))
      {
        bmpFound = true;
        bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                        Adafruit_BMP280::SAMPLING_X2,
                        Adafruit_BMP280::SAMPLING_X16,
                        Adafruit_BMP280::FILTER_X16,
                        Adafruit_BMP280::STANDBY_MS_500);
      }
      else
        delay(100);
    }
    Serial.println(bmpFound ? "BMP280 Initialized!" : "BMP280 not found!");
  }

  if (!bh1750Found)
  {
    for (uint8_t i = 0; i < 3 && !bh1750Found; i++)
    {
      if (lightSaber.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, 0x23, &Wire))
        bh1750Found = true;
      else
        delay(100);
    }
    Serial.println(bh1750Found ? "BH1750 Initialized!" : "BH1750 not found!");
  }

  if (!mlxFound)
  {
    for (uint8_t i = 0; i < 3 && !mlxFound; i++)
    {
      if (mlx.begin(0x5A, &Wire))
        mlxFound = true;
      else
        delay(100);
    }
    Serial.println(mlxFound ? "MLX90614 Initialized!" : "MLX90614 not found!");
  }
}

/*-----------------------------Read all sensors-----------------------------*/
struct Readings
{
  float amb_temperature, amb_humidity, pressure, altitude, light_intensity;
  float leaf_temperature, mlx_ambient, delta_T;
  float sm20, sm30;
  int sm20_raw, sm30_raw;
  SoilData soil;
};

Readings readAllSensors()
{
  Readings r;

  /*---------------------Retry missing I2C sensors-----------------------*/
  static uint8_t retryCounter = 0;
  if ((!bmpFound || !bh1750Found || !mlxFound) && ++retryCounter >= 5)
  {
    retryCounter = 0;
    initI2CSensors();
  }

  /*---------------------DHT22-----------------------*/
  r.amb_humidity = dht.readHumidity();
  r.amb_temperature = dht.readTemperature();

  /*---------------------BMP280-----------------------*/
  r.pressure = NAN;
  r.altitude = NAN;
  if (bmpFound)
  {
    r.pressure = bmp.readPressure() / 100.0F; // Pa -> hPa
    r.altitude = bmp.readAltitude(1013.25);
  }

  /*---------------------BH1750-----------------------*/
  r.light_intensity = NAN;
  if (bh1750Found)
  {
    float lx = lightSaber.readLightLevel();
    if (lx >= 0)
      r.light_intensity = lx;
  }

  /*---------------------MLX90614-----------------------*/
  r.leaf_temperature = NAN; // object (leaf) temperature
  r.mlx_ambient = NAN;      // sensor's own ambient temperature
  if (mlxFound)
  {
    float obj = mlx.readObjectTempC();
    float amb = mlx.readAmbientTempC();
    if (!isnan(obj) && obj > -40 && obj < 125)
      r.leaf_temperature = obj;
    if (!isnan(amb) && amb > -40 && amb < 125)
      r.mlx_ambient = amb;
  }

  // Leaf-air temperature difference (key water-stress feature)
  r.delta_T = NAN;
  if (!isnan(r.leaf_temperature) && !isnan(r.amb_temperature))
    r.delta_T = r.leaf_temperature - r.amb_temperature;

  /*---------------------8-in-1 NPK-----------------------*/
  r.soil = readSoilSensor();

  /*---------------------Capacitive Soil Moisture-----------------------*/
  r.sm20_raw = readADCAvg(SM20_PIN);
  r.sm30_raw = readADCAvg(SM30_PIN);
  r.sm20 = rawToMoisture(r.sm20_raw, SM20_DRY, SM20_WET);
  r.sm30 = rawToMoisture(r.sm30_raw, SM30_DRY, SM30_WET);

  /*---------------------Print Readings-----------------------*/
  Serial.println();
  Serial.println("DHT22:");
  printValue("  Amb. Temperature : ", r.amb_temperature, 2, " °C");
  printValue("  Amb. Humidity    : ", r.amb_humidity, 2, " %");

  Serial.println("BMP280:");
  printValue("  Pressure         : ", r.pressure, 2, " hPa");
  printValue("  Altitude         : ", r.altitude, 2, " m");

  Serial.println("BH1750:");
  printValue("  Light Intensity  : ", r.light_intensity, 2, " lux");

  Serial.println("MLX90614:");
  printValue("  Leaf Temperature : ", r.leaf_temperature, 2, " °C");
  printValue("  Sensor Ambient   : ", r.mlx_ambient, 2, " °C");
  printValue("  Leaf-Air dT      : ", r.delta_T, 2, " °C");

  Serial.println("Capacitive Soil Moisture:");
  Serial.printf("  SM20 (GPIO35)    : %.1f %%  (raw %d)\n", r.sm20, r.sm20_raw);
  Serial.printf("  SM30 (GPIO34)    : %.1f %%  (raw %d)\n", r.sm30, r.sm30_raw);

  Serial.println("8-in-1 Soil Sensor:");
  printValue("  Soil Temperature : ", r.soil.temperature, 1, " °C");
  printValue("  Soil Moisture10  : ", r.soil.moisture, 1, " %");
  printValue("  Salinity         : ", r.soil.salinity, 0, "");
  printValue("  EC               : ", r.soil.ec, 0, " uS/cm");
  printValue("  pH               : ", r.soil.ph, 2, "");
  printValue("  Nitrogen         : ", r.soil.nitrogen, 0, " mg/kg");
  printValue("  Phosphorus       : ", r.soil.phosphorus, 0, " mg/kg");
  printValue("  Potassium        : ", r.soil.potassium, 0, " mg/kg");

  return r;
}

String buildPacket(const Readings &r, uint32_t id)
{
  String loraPacket = "";
  loraPacket += "ID:";
  loraPacket += id;

  addField(loraPacket, "T", r.amb_temperature, 2);
  addField(loraPacket, "H", r.amb_humidity, 2);
  addField(loraPacket, "PR", r.pressure, 2);
  addField(loraPacket, "AL", r.altitude, 1);
  addField(loraPacket, "L", r.light_intensity, 1);
  addField(loraPacket, "LT", r.leaf_temperature, 2);
  addField(loraPacket, "MA", r.mlx_ambient, 2);
  addField(loraPacket, "DT", r.delta_T, 2);
  addField(loraPacket, "ST", r.soil.temperature, 1);
  addField(loraPacket, "SM10", r.soil.moisture, 1);
  addField(loraPacket, "SM20", r.sm20, 1);
  addField(loraPacket, "SM30", r.sm30, 1);
  addField(loraPacket, "SAL", r.soil.salinity, 0);
  addField(loraPacket, "EC", r.soil.ec, 0);
  addField(loraPacket, "PH", r.soil.ph, 2);
  addField(loraPacket, "N", r.soil.nitrogen, 0);
  addField(loraPacket, "P", r.soil.phosphorus, 0);
  addField(loraPacket, "K", r.soil.potassium, 0);
  return loraPacket;
}

/*==================================================================*/
/*                          RADIO                                    */
/*==================================================================*/
bool initRadio()
{
  int st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC,
                       LORA_TX_POWER, LORA_PREAMBLE, 0);
  if (st == RADIOLIB_ERR_NONE)
    st = radio.setCurrentLimit(140); // RadioLib default is 60 mA - too low for PA_BOOST
  if (st == RADIOLIB_ERR_NONE)
    st = radio.setCRC(true);
  if (st != RADIOLIB_ERR_NONE)
  {
    Serial.printf("[Error] LoRa Initialization failed! RadioLib code %d\n", st);
    return false;
  }
  return true;
}

// Transmit with an airtime health check (a wrong airtime means the RA-02
// lost its settings, e.g. after a power dip -> re-initialise it).
bool transmit(const uint8_t *pkt, int len)
{
  unsigned long t0 = millis();
  int st = radio.transmit((uint8_t *)pkt, len);
  unsigned long dt = millis() - t0;
  unsigned long expected = (unsigned long)(radio.getTimeOnAir(len) / 1000);

  if (st != RADIOLIB_ERR_NONE)
    Serial.printf("[LoRa] Send FAILED, RadioLib code %d\n", st);
  else
    Serial.printf("[LoRa] Reading sent | %d bytes | airtime %lu ms (expected %lu ms)\n", len, dt, expected);

  if (st != RADIOLIB_ERR_NONE || dt < expected * 8 / 10 || dt > expected * 12 / 10 + 50)
  {
    Serial.println("!! Radio settings look wrong (airtime mismatch) - check RA-02 3.3V/GND/RST. Re-initialising...");
    initRadio();
    return false;
  }
  return true;
}

/*==================================================================*/
/*                     MEASURE + SEND (plaintext)                    */
/*==================================================================*/
void measureAndSend()
{
  Readings r = readAllSensors();
  Serial.println("--------------------------------------");

  packetId++;
  String loraPacket = buildPacket(r, packetId);
  Serial.println("Packet: " + loraPacket);

  if (loraPacket.length() > LORA_MAX_PACKET)
  {
    Serial.printf("[LoRa] Packet too long (%u bytes, max %d), not sent\n",
                  (unsigned)loraPacket.length(), LORA_MAX_PACKET);
    return;
  }

  transmit((const uint8_t *)loraPacket.c_str(), loraPacket.length());
}

/*--------------------------------------------------------------------*/
void setup()
{
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("Crop Stress Measurement - SRZ_CS Irrigation Sensor Node (no encryption)");

  /*-----------------------DHT22 Init--------------------*/
  dht.begin();
  Serial.println("DHT22 Initialized!");

  /*-----------------------I2C Init--------------------*/
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(100);
  Serial.println("I2C Initialized!");

  /*-----------------------BMP280 + BH1750 + MLX90614 Init--------------------*/
  initI2CSensors();

  /*-----------------------Capacitive Soil Moisture Init--------------------*/
  setupADC();
  Serial.println("Soil Moisture sensors Initialized! SM20=GPIO35, SM30=GPIO34");

  /*-----------------------8-in-1 NPK Init--------------------*/
  RS485Serial.begin(NPK_BAUD, SERIAL_8N1, NPK_RXD, NPK_TXD);
  Serial.println("NPK RS485 (UART2) Initialized! RX=16, TX=17, 9600 8N1");

  /*-----------------------LoRa Init--------------------*/
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  if (!initRadio())
  {
    while (1)
      delay(1000);
  }
  Serial.printf("LoRa Initialized: %.1f MHz | SF%d | BW %.0f kHz | CR 4/%d | sync 0x%02X | "
                "preamble %d | %d dBm | every %lu s\n",
                LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, LORA_CR, LORA_SYNC,
                LORA_PREAMBLE, LORA_TX_POWER, (unsigned long)(DATA_INTERVAL_MS / 1000));

  Serial.println();
  Serial.println("Initialization Complete! Starting Measurements...");
  Serial.println("Commands: s = measure + send now");

  measureAndSend(); // first reading straight away
  previousMillis = millis();
}

/*--------------------------------------------------------------------*/
void loop()
{
  if (millis() - previousMillis >= DATA_INTERVAL_MS)
  {
    previousMillis = millis();
    measureAndSend();
  }

  if (Serial.available())
  {
    char c = Serial.read();
    if (c == 's')
    {
      measureAndSend();
      previousMillis = millis();
    }
  }
  delay(5);
}