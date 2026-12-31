#define ENABLE_BLE 1
#define ENABLE_TFT_DISPLAY 1

#define UART_CLOCK 115200
#define I2C_CLOCK 400000

#define CRC8 0x07 // CRC-8/SMBus
#define CRC_BITS 8

#define METADATA_LENGTH 4
#define RAWDATA_LENGTH 16
#define ADV_DATA_LENGTH (METADATA_LENGTH + RAWDATA_LENGTH)

#define SSV32X32_SLAVE_ADDR 0x0a



#include <SoftWire.h>

#if ENABLE_BLE
#include <ArduinoBLE.h>
#endif

#if ENABLE_TFT_DISPLAY
# include <SPI.h>
# include <Adafruit_GFX.h>
# include <Adafruit_ST7735.h>
# include <Adafruit_seesaw.h>
# include <Adafruit_TFTShield18.h>
# include <Fonts/FreeMonoBold9pt7b.h>
# define USE_GREEN_AS_TEMPERATURE
# define TFT_CS 10
# define TFT_RST -1
# define TFT_DC 8
#endif

SoftWire sw(2, 3); // Use SDA: D2, SCL: D3
uint8_t swTxBuffer[16];
uint8_t swRxBuffer[2049];

enum SSV32X32_FPS {
  SSV32X32_FPS_1 = 0x00,
  SSV32X32_FPS_2 = 0x01,
  SSV32X32_FPS_4 = 0x02,
  SSV32X32_FPS_8 = 0x03,
};

class SSV32X32
{
private:
  SoftWire *wire;
  uint8_t slave_addr;
  uint16_t values[32*32];

public:
  void init(SoftWire *_wire, uint8_t _slave_addr)
  {
    this->wire = _wire;
    this->slave_addr = _slave_addr;
  }

  uint16_t values_size(void)
  {
    return 32*32;
  }

  int start(void)
  {
    this->wire->beginTransmission(this->slave_addr);
    this->wire->write(0x01);
    return this->wire->endTransmission();
  }

  int stop(void)
  {
    this->wire->beginTransmission(this->slave_addr);
    this->wire->write(0x00);
    return this->wire->endTransmission();
  }

  uint16_t *get_values(void)
  {
    return this->values;
  }

  int set_config(bool enable_pec, enum SSV32X32_FPS framerate)
  {
    uint8_t fps = (uint8_t)framerate;
    this->wire->beginTransmission(this->slave_addr);
    this->wire->write(0xf7);
    this->wire->write((enable_pec ? 0x08 : 0x00) | fps);
    Serial.print((enable_pec ? 0x08 : 0x00) | fps);
    return this->wire->endTransmission();
  }

  uint8_t read_status(void)
  {
    uint8_t data = 0;

    this->wire->beginTransmission(this->slave_addr);
    this->wire->write(0xf7);
    this->wire->endTransmission(false);
    this->wire->requestFrom(this->slave_addr, 1);
    if (this->wire->available())
    {
      data = this->wire->read();
    }
    return data;
  }

  void read_temperature(void)
  {
    size_t i;
    uint8_t low, high;
    
    // Use lower SoftWire functions for using larger buffer size than uint8_t
    if (this->wire->startWrite(this->slave_addr) != 0)
    {
      this->wire->stop();
      return;
    }
    this->wire->llWrite(0x02);
    if (this->wire->repeatedStart(this->slave_addr, SoftWire::readMode) != 0)
    {
      // Failed to start sequencial read
      this->wire->stop();
      return;
    }

    for (i = 0; i < 32 * 32; i++)
    {
      this->wire->readThenAck(low);
      if (i < (32 * 32) - 1)
      {
        this->wire->readThenAck(high);
      }
      else
      {
        // Send NACK to stop communication at the last data.
        this->wire->readThenNack(high);
      }
      this->values[i] = (static_cast<uint16_t>(high) << 8) | low;
    }
    this->wire->stop();
  }
};


////
//// Instances
////
SSV32X32 sensor;

#if ENABLE_TFT_DISPLAY
Adafruit_TFTShield18 ss;
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);
#endif

uint8_t
crc8(const void *ptr, size_t len)
{
  const uint8_t *val = (uint8_t *)ptr;
  const size_t crc_bits = 8; // CRC-8
  uint8_t remainder = 0;
  uint8_t bucket = 0;
  size_t bytes = 0;
  int msb_flag = 0;

  if (val == nullptr)
  {
    return 0;
  }
  // Calculate CRC remainder
  if (len > 0)
  {
    remainder = val[0];
    bytes = 1;
  }
  for (; bytes <= len; bytes++)
  {
    if (bytes < len)
    {
      bucket = val[bytes];
    }
    else
    {
      bucket = 0;
    }
    for (int b = 0; b < crc_bits; b++)
    {
      msb_flag = remainder & 0x80;
      remainder = (remainder << 1) | ((bucket & 0x80) ? 1 : 0);
      bucket <<= 1;
      if (msb_flag)
      {
        remainder = remainder ^ CRC8;
      }
    }
  }
  return remainder;
}

uint8_t clamp8(uint16_t val)
{
  if (val > 255)
  {
    val = 255;
  }
  return val;
}

void setup()
{
  delay(500);
  // Initialize hardware:
  // Serial is the USB serial port
  Serial.begin(UART_CLOCK);
  while (!Serial);

#if ENABLE_TFT_DISPLAY
  if (!ss.begin()) {
    Serial.println("seesaw could not be initialized!");
    while (1);
  }
  ss.setBacklight(TFTSHIELD_BACKLIGHT_OFF);
  ss.tftReset();
  tft.initR(INITR_BLACKTAB);
  ss.setBacklight(TFTSHIELD_BACKLIGHT_ON);
#endif

  // Initialize I2C
  sw.setTxBuffer(swTxBuffer, sizeof(swTxBuffer));
  sw.setRxBuffer(swRxBuffer, sizeof(swRxBuffer));
  sw.setClock(I2C_CLOCK);
  sw.setDelay_us(5);
  sw.setTimeout(1000);
  sw.begin();

  // Thermal sensor
  int error = 0;
  sensor.init(&sw, SSV32X32_SLAVE_ADDR);
  //// Set config
  error = sensor.set_config(false, SSV32X32_FPS_2);
  Serial.print("set_config: ");
  Serial.println(error);
  delay(100);
  //// Get status
  Serial.print("status: ");
  Serial.println(sensor.read_status());
  delay(100);
  //// Start
  error = sensor.start();
  Serial.print("start: ");
  Serial.println(error);
  delay(1000);

#if ENABLE_BLE
  if (!BLE.begin())
  {
    Serial.println("starting Bluetooth Low Energy module failed!");
    while (1);
  }
#endif

  Serial.write("setup is done.\n");
}

#if ENABLE_TFT_DISPLAY
void testlines(uint16_t color) {
  tft.fillScreen(ST77XX_BLACK);
  for (int16_t x=0; x < tft.width(); x+=6) {
    tft.drawLine(0, 0, x, tft.height()-1, color);
    delay(0);
  }
  for (int16_t y=0; y < tft.height(); y+=6) {
    tft.drawLine(0, 0, tft.width()-1, y, color);
    delay(0);
  }

  tft.fillScreen(ST77XX_BLACK);
  for (int16_t x=0; x < tft.width(); x+=6) {
    tft.drawLine(tft.width()-1, 0, x, tft.height()-1, color);
    delay(0);
  }
  for (int16_t y=0; y < tft.height(); y+=6) {
    tft.drawLine(tft.width()-1, 0, 0, y, color);
    delay(0);
  }

  tft.fillScreen(ST77XX_BLACK);
  for (int16_t x=0; x < tft.width(); x+=6) {
    tft.drawLine(0, tft.height()-1, x, 0, color);
    delay(0);
  }
  for (int16_t y=0; y < tft.height(); y+=6) {
    tft.drawLine(0, tft.height()-1, tft.width()-1, y, color);
    delay(0);
  }

  tft.fillScreen(ST77XX_BLACK);
  for (int16_t x=0; x < tft.width(); x+=6) {
    tft.drawLine(tft.width()-1, tft.height()-1, x, 0, color);
    delay(0);
  }
  for (int16_t y=0; y < tft.height(); y+=6) {
    tft.drawLine(tft.width()-1, tft.height()-1, 0, y, color);
    delay(0);
  }
}

void
drawImage(uint16_t *data)
{
  tft.startWrite();
  tft.setAddrWindow(0, 0, 128, 128);
  for (int i = 0; i < 32; i++)
  {
    for (int k = 0; k < 4; k++)
    {
      for (int j = 0; j < 32; j++)
      {
#ifdef USE_GREEN_AS_TEMPERATURE
        uint16_t color = static_cast<uint16_t>(static_cast<float>(0x07e0) / 400.0f * data[32 * i + j]) & 0x07e0; // Green
#else
        uint16_t color = static_cast<uint16_t>(static_cast<float>(0xf800) / 400.0f * data[32 * i + j]) & 0xf800; // Red
#endif
        for (int l = 0; l < 4; l++)
        {
          tft.pushColor(color);
        }
      }
    }
  }
  tft.endWrite();
}
#endif

void
loop()
{
  uint16_t rawdata[32 * 32];

#if ENABLE_TFT_DISPLAY
  tft.fillScreen(ST77XX_BLACK);
  testlines(ST77XX_GREEN);
  delay(500);
#endif

  while (1)
  {
    Serial.write("capture");
    sensor.read_temperature();
    uint16_t *values = sensor.get_values();
    memcpy(rawdata, values, sizeof(rawdata));

#if ENABLE_TFT_DISPLAY
    // Draw TFT
    drawImage(values);
#endif

    for (int i = 0; i < 32; i++)
    {
      for (int j = 0; j < 32; j++)
      {
        Serial.print(rawdata[i * 32 + j]);
        Serial.print(" ");
      }
      Serial.print("\n");
    }
  
#if ENABLE_BLE
    uint8_t header[ADV_DATA_LENGTH];
    header[0] = 0xfc; // type: SSV32x32
    header[1] = 0x00; // type: header
    header[2] = 32*32/16; // packet length
    header[3] = 'C';
    header[4] = 'R';
    header[5] = 'C';
    header[6] = 0x00;
    header[7] = crc8(rawdata, 2 * 32 * 32);

    uint8_t payload[ADV_DATA_LENGTH];
    BLEAdvertisingData adv_data;
    BLEAdvertisingData scan_data;
    scan_data.setLocalName("UNO_R4_WiFi");
    BLE.setScanResponseData(scan_data);

    // Send header
    BLE.stopAdvertise();
    adv_data.clear();
    adv_data.setManufacturerData(0xffff, header, sizeof(header));
    BLE.setAdvertisingData(adv_data);
    BLE.advertise();
    delay(1500);

    // Payload
    payload[0] = 0xfc; // type: SSV32X32
    payload[1] = 0x10; // type: data
    for (size_t i = 0; i < 32 * 2; i++) // 32 * 32 / (16 [bytes])
    {
      payload[2] = i; // index
      payload[3] = RAWDATA_LENGTH; // length

      Serial.print("send ");
      Serial.print(i + 1);
      Serial.print("/");
      Serial.print(32 * 2);
      Serial.print("\n");
      for (size_t k = 0; k < RAWDATA_LENGTH; k++)
      {
        payload[METADATA_LENGTH + k] = clamp8(rawdata[i * RAWDATA_LENGTH + k] / 10);
      }

      // Send part of data via Bluetooth advertise
      BLE.stopAdvertise();
      adv_data.clear();
      adv_data.setManufacturerData(0xffff, payload, sizeof(payload));
      BLE.setAdvertisingData(adv_data);
      BLE.advertise();

# if ENABLE_TFT_DISPLAY
      // Draw new image
      sensor.read_temperature();
      values = sensor.get_values();
      drawImage(values);
# endif

      delay(500);
    }
#endif
  }
}
