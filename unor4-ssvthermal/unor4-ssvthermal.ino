#include <SPI.h>
#include <SoftWire.h>
#include <ArduinoBLE.h>

const int CS_pin = 10;

SoftWire sw(SDA, SCL);
uint8_t swTxBuffer[16];
uint8_t swRxBuffer[2049];

#define CRC8 0x07 // CRC-8/SMBus
#define CRC_BITS 8

#define ADVERTISING_RAW_DATA_SIZE 16

#define SSV32X32_SLAVE_ADDR 0x0a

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
    this-wire->stop();
  }
};

SSV32X32 sensor;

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
  Serial.begin(9600);
  while (!Serial);

  // Initialize SPI
  pinMode(CS_pin, OUTPUT);
  SPI.begin();
  digitalWrite(CS_pin, LOW);
  SPI.transfer(0x00);
  digitalWrite(CS_pin, HIGH);

  // Initialize I2C
  sw.setTxBuffer(swTxBuffer, sizeof(swTxBuffer));
  sw.setRxBuffer(swRxBuffer, sizeof(swRxBuffer));
  sw.setClock(100000);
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

  if (!BLE.begin())
  {
    Serial.println("starting Bluetooth Low Energy module failed!");
    while (1);
  }

  Serial.write("setup is done.\n");
}

void loop()
{
  while (1)
  {
    Serial.write("capture");
    sensor.read_temperature();
    uint16_t *values = sensor.get_values();
    for (int i = 0; i < 32; i++)
    {
      for (int j = 0; j < 32; j++)
      {
        Serial.print(values[i * 32 + j]);
        Serial.print(" ");
      }
      Serial.print("\n");
    }
    
    uint8_t header[ADVERTISING_RAW_DATA_SIZE];
    header[0] = 32*32/16; // packet length
    header[1] = 'C';
    header[2] = 'R';
    header[3] = 'C';
    header[4] = 0x00;
    header[5] = crc8(values, 2*32*32);

    uint8_t payload[16];
    BLEAdvertisingData adv_data;
    BLEAdvertisingData scan_data;
    scan_data.setLocalName("UNO_R4_WiFi");
    BLE.setScanResponseData(scan_data);

    // Send header
    BLE.stopAdvertise();
    adv_data.clear();
    adv_data.setManufacturerData(0xfeff, header, sizeof(header));
    BLE.setAdvertisingData(adv_data);
    BLE.advertise();
    delay(2000);

    for (size_t i = 0; i < 32 * 2; i++) // 32 * 32 / (16 [bytes])
    {
      uint8_t tmp[16];

      Serial.print("send ");
      Serial.print(i + 1);
      Serial.print("/");
      Serial.print(32 * 2);
      Serial.print("\n");
      for (size_t k = 0; k < 16; k++)
      {
        tmp[k] = clamp8(values[i * 16 + k] / 10);
      }
      memcpy(payload, tmp, 16);

      // Send part of data via Bluetooth advertise
      BLE.stopAdvertise();
      adv_data.clear();
      adv_data.setManufacturerData(0x00ff + (i << 8), payload, sizeof(payload));
      BLE.setAdvertisingData(adv_data);
      BLE.advertise();

      delay(3000);
    }

    delay(3000);
  }
}
