#include <stdint.h>
#include <string.h>
#include <math.h>

#include <sys/types.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include <Arduino.h>

#include <Wire.h>             // I2C for pressure sensor and charge controller
#include <SPI.h>

#include "main.h"

#include "esp_core_dump.h"

#ifdef WITH_BT4_SPP
#include "bt4.h"
#endif

#ifdef WITH_BT_SPP
#include "BluetoothSerial.h"
#endif

#ifdef WITH_BLE_SPP
#include "ble_spp.h"
SemaphoreHandle_t BLE_Mutex;
#endif

#ifdef WITH_WIFI
#include "wifi.h"

  #ifdef WITH_UPLOAD
  #include "upload.h"
  #endif

  #ifdef WITH_OTA_HTTPS
  #include "ota_https.h"
  #endif
#endif // WITH_WIFI

#ifdef WITH_ODID_RX
#include "odid_rx.h"
#endif

#ifdef WITH_AP
#include "ap.h"
#endif

#ifdef WITH_RTC
#include "driver/rtc_io.h"
#include "soc/rtc.h"
#endif

#ifdef WITH_SLEEP
#include <esp_sleep.h>
#endif

#if defined(Button_Pin) || defined(Button1_Pin) || defined(Button2_Pin)
#include "Button2.h"
#endif

// #include "driver/temperature_sensor.h"  // internal ESP32 temperature sensor

#include "oled.h"

#include "gps.h"
// #include "rf.h"
#include "ogn-radio.h"
#include "sens.h"
#include "proc.h"
#include "log.h"

#include "nmea.h"

#include "driver/gpio.h"      // ESP32 GPIO driver
#include "driver/uart.h"      // ESP32 UART driver

#include "driver/adc.h"
#include "esp_adc_cal.h"

#include "nvs.h"
#include "nvs_flash.h"

#ifdef WITH_SPIFFS
#include "esp_vfs_fat.h"
#include "esp_spiffs.h"
#endif

#ifdef WITH_SD
#include "esp_vfs_fat.h"
#include "driver/sdmmc_host.h"
#include "driver/spi_common.h"
#include "driver/sdspi_host.h"
#include "sdmmc_cmd.h"
#endif

#ifdef WITH_EPAPER
#include "epd.h"
#endif

#ifdef WITH_THINKNODE_M5
#include <PCA9557.h>
#endif

#if defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)
#include "tft.h"
#endif

#ifdef WITH_USBMSC
#include "USB.h"
#include "USBMSC.h"
// #include "USBCDC.h"
#endif

#ifdef WITH_SDLOG
#include "sdlog.h"
#endif

#if defined(WITH_SD) && defined(WITH_LOOKOUT)
#include "ddb.h"
#endif

#ifdef WITH_SDLOG
IGC_Key IGC_SignKey;
#endif

// =======================================================================================================

uint64_t getUniqueMAC(void)                                  // 48-bit unique ID of the ESP32 chip
{ uint8_t MAC[6]; esp_efuse_mac_get_default(MAC);
  uint64_t ID=MAC[0];
  for(int Idx=1; Idx<6; Idx++)
  { ID<<=8; ID|=MAC[Idx]; }
  return ID; }

uint64_t getUniqueID(void) { return getUniqueMAC(); }         // get unique serial ID of the CPU/chip
uint32_t getUniqueAddress(void) { return getUniqueMAC()&0x00FFFFFF; } // get unique OGN address

Word32x2 Random = { 0x0123456789ABCDEF };

HardItems HardwareStatus = { 0 };

// =======================================================================================================
// VS to store parameters and other data

static int NVS_Init(void)
{ // nvs_flash_erase();                     // for debug only
  esp_err_t Err = nvs_flash_init();
  if(Err==ESP_ERR_NVS_NO_FREE_PAGES)
  { nvs_flash_erase();
    Err=nvs_flash_init(); }
  return Err; }

esp_err_t WriteToNVS(void *Blob, size_t BlobSize, const char *Name, const char *NameSpace)
{ nvs_handle Handle;
  esp_err_t Err = nvs_open(NameSpace, NVS_READWRITE, &Handle);
  if(Err!=ESP_OK) return Err;
  Err = nvs_set_blob(Handle, Name, Blob, BlobSize);
  if(Err==ESP_OK) Err = nvs_commit(Handle);
  nvs_close(Handle);
  return Err; }

esp_err_t ReadFromNVS(void *Blob, size_t BlobSize, const char *Name, const char *NameSpace)
{ nvs_handle Handle;
  esp_err_t Err = nvs_open(NameSpace, NVS_READWRITE, &Handle);
  if(Err!=ESP_OK) return Err;
  size_t Size=0;
  Err = nvs_get_blob(Handle, Name, 0, &Size);
  if(Err==ESP_OK && Size==BlobSize)
    Err = nvs_get_blob(Handle, Name, Blob, &Size);
  else
    Err=ESP_ERR_NVS_NOT_FOUND;
  nvs_close(Handle);
  return Err; }

// =======================================================================================================

SemaphoreHandle_t CONS_Mutex;                // Mut-Ex for the Console
SemaphoreHandle_t I2C_Mutex;                 // Mut-Ex for the I2C
SemaphoreHandle_t WIFI_Mutex;                // Mut-Ex for the WIFI

// =======================================================================================================

#ifdef WITH_SPIFFS

#ifdef WITH_SPIFFS_FAT // FAT replaces SPIFFS, hopefully no performace and reliability issues

static wl_handle_t SPIFFS_Handle = WL_INVALID_HANDLE;
       bool        SPIFFS_Mounted = false;

static const char *SPIFFS_Path="/spiffs";
static const char *SPIFFS_Label="intlog";
static const int   SPIFFS_MaxOpenFiles=6;

void SPIFFS_unMount(void)
{ if(!SPIFFS_Mounted) return;
  SPIFFS_Mounted=0;                                              // signal the file system is to be unmounted
  Serial.printf("SPIFFS/FAT unmount\n");
  vTaskDelay(100);                                               // give a bit of time for the log to close files
  esp_vfs_fat_spiflash_unmount(SPIFFS_Path, SPIFFS_Handle); }

void SPIFFS_Mount(void)
{ if(SPIFFS_Mounted) return;
  esp_vfs_fat_mount_config_t FSconf;
  FSconf.max_files = SPIFFS_MaxOpenFiles;
  FSconf.format_if_mount_failed = true;
  FSconf.allocation_unit_size = 4096;
  int Ret=esp_vfs_fat_spiflash_mount(SPIFFS_Path, SPIFFS_Label, &FSconf, &SPIFFS_Handle);
  Serial.printf("SPIFFS/FAT mount(%d)\n", Ret);
  SPIFFS_Mounted = Ret==ESP_OK; }

int SPIFFS_Info(size_t &Total, size_t &Used, const char *Label)
{ Total=0; Used=0;
  if(!SPIFFS_Mounted) return 0;
  if(Label==0) Label=SPIFFS_Label;
  FATFS *FS=0;
  DWORD FreeClusters;
  int Ret = f_getfree("0:", &FreeClusters, &FS);
  // if(Ret=!FR_OK) return Ret;
  if(FS==0) return 0;
  size_t TotalSectors = (FS->n_fatent-2) * FS->csize;
  size_t FreeSectors = FreeClusters * FS->csize;
  Total = TotalSectors * FS->ssize;
  Used  = (TotalSectors-FreeSectors) * FS->ssize;
  return 0; }

#else // SPIFFS: gives troubles when more than few files are open

void SPIFFS_Mount(void)
{ esp_vfs_spiffs_conf_t FSconf =
  { base_path: SPIFFS_Path,
    partition_label: SPIFFS_Label,
    max_files: SPIFFS_MaxOpenFiles,
    format_if_mount_failed: true };
  int Ret=esp_vfs_spiffs_register(&FSconf);
  SPIFFS_Mounted = Ret==ESP_OK; }

int SPIFFS_Info(size_t &Total, size_t &Used, const char *Label)
{ if(Label==0) Label=SPIFFS_Label;
  return esp_spiffs_info(Label, &Total, &Used); }

#endif
#endif

#ifdef WITH_SD

static sdmmc_host_t        SD_Host = SDSPI_HOST_DEFAULT();
static const char         *SD_BasePath = "/sdcard";
static spi_bus_config_t    SD_BusConfig =
  { .mosi_io_num = SD_PinMOSI,
    .miso_io_num = SD_PinMISO,
    .sclk_io_num = SD_PinSCK,
    .quadwp_io_num = -1,
    .quadhd_io_num = -1,
    .data4_io_num = -1,
    .data5_io_num = -1,
    .data6_io_num = -1,
    .data7_io_num = -1,
    .max_transfer_sz = 4000,
    .flags = 0,
    .intr_flags = 0 };
static sdspi_device_config_t SD_SlotConfig = SDSPI_DEVICE_CONFIG_DEFAULT();

static esp_vfs_fat_sdmmc_mount_config_t SD_MountConfig =
  { .format_if_mount_failed = false,
    .max_files = 5,
    /* .allocation_unit_size = 16 * 1024 */ };

sdmmc_card_t *SD_Card = 0;
static bool   SD_BusReady = false;

bool      SD_isMounted(void) { return SD_Card; }
int       SD_getSectors(void) { return SD_Card->csd.capacity; }
int       SD_getSectorSize(void) { return SD_Card->csd.sector_size; }

void SD_Unmount(void)
{ if(SD_Card)
  { esp_vfs_fat_sdcard_unmount(SD_BasePath, SD_Card);
    SD_Card=0; }
}

static esp_err_t SD_InitBus(void)
{ if(SD_BusReady) return ESP_OK;
  SD_Host = (sdmmc_host_t)SDSPI_HOST_DEFAULT();
#ifdef SD_SPI_HOST
  SD_Host.slot = SD_SPI_HOST;
#else
  SD_Host.slot = SPI3_HOST;
#endif
  SD_Host.max_freq_khz = SDMMC_FREQ_PROBING;
  SD_SlotConfig = (sdspi_device_config_t)SDSPI_DEVICE_CONFIG_DEFAULT();
  SD_SlotConfig.host_id   = (spi_host_device_t)SD_Host.slot;
  SD_SlotConfig.gpio_cs   = (gpio_num_t)SD_PinCS;
#ifdef IMU_PinCS
  pinMode(IMU_PinCS, OUTPUT);
  digitalWrite(IMU_PinCS, HIGH);
#endif
  pinMode(SD_PinCS, OUTPUT);
  digitalWrite(SD_PinCS, HIGH);
  pinMode(SD_PinMISO, INPUT_PULLUP);
  pinMode(SD_PinMOSI, INPUT_PULLUP);
  pinMode(SD_PinSCK, INPUT_PULLUP);
  esp_err_t Ret = spi_bus_initialize((spi_host_device_t)SD_Host.slot, &SD_BusConfig, SD_SPI_DMA);
  if(Ret!=ESP_OK && Ret!=ESP_ERR_INVALID_STATE)
  { Serial.printf("SD spi_bus_initialize failed (%d)\n", Ret);
    return Ret; }
  SD_BusReady = true;
  return ESP_OK; }

esp_err_t SD_Mount(void)
{ if(SD_Card) return ESP_OK;
  if(!SD_BusReady)
  { esp_err_t Ret = SD_InitBus();
    if(Ret!=ESP_OK) return Ret; }
  esp_err_t Ret = esp_vfs_fat_sdspi_mount(SD_BasePath, &SD_Host, &SD_SlotConfig, &SD_MountConfig, &SD_Card);
  if(Ret!=ESP_OK) SD_Unmount();
  return Ret; } // ESP_OK => all good, ESP_FAIL => failed to mount file system, other => failed to init. the SD card

static esp_err_t SD_Init(void)
{
#ifdef SD_MOUNT_START_DELAY
  delay(SD_MOUNT_START_DELAY);
#endif
#ifndef SD_MOUNT_RETRIES
#define SD_MOUNT_RETRIES 1
#endif
#ifndef SD_MOUNT_RETRY_DELAY
#define SD_MOUNT_RETRY_DELAY 0
#endif
  esp_err_t Ret = ESP_FAIL;
  for(uint8_t Try=0; Try<SD_MOUNT_RETRIES; Try++)
  { Ret = SD_Mount();
    if(Ret==ESP_OK) break;
    if(Try+1<SD_MOUNT_RETRIES && SD_MOUNT_RETRY_DELAY>0) delay(SD_MOUNT_RETRY_DELAY); }
  Serial.printf("SD mount(%d)\n", Ret);
  return Ret; } // ESP_OK => all good, ESP_FAIL => failed to mount file system, other => failed to init. the SD card

#endif

#ifdef WITH_USBMSC

static USBMSC MSC;                                  // USB-memory-device
       USBCDC USBSerial;

static uint32_t SPIFFS_Blocks = 0;

static int32_t MSC_read_cb(uint32_t lba, uint32_t offset, void *buffer, uint32_t bufsize)
{ size_t addr = (size_t)lba * 512 + offset;
  return wl_read(SPIFFS_Handle, addr, buffer, bufsize) == ESP_OK ? (int32_t)bufsize : -1; }

static int32_t MSC_write_cb(uint32_t lba, uint32_t offset, uint8_t *buffer, uint32_t bufsize)
{ size_t addr = (size_t)lba * 512 + offset;
  return wl_write(SPIFFS_Handle, addr, buffer, bufsize) == ESP_OK ? (int32_t)bufsize : -1; }

static bool MSC_startstop_cb(uint8_t power_condition, bool start, bool load_eject)
{ // (void)power_condition;
  if(load_eject && !start) // when USB disconnected then mount SPIFFS for internal logging
  { SPIFFS_Mount(); }
  else if(start)           // when USB connected then unmount SPIFFS for internal logging
  { SPIFFS_unMount(); }
  return true; }

static void USBMSC_Begin(void)
{ size_t Bytes = wl_size(SPIFFS_Handle);
  SPIFFS_Blocks = (uint32_t)(Bytes/512);
  MSC.vendorID("OGN");
  MSC.productID("FlashLog");
  MSC.productRevision("1.0");
  MSC.onRead(MSC_read_cb);
  MSC.onWrite(MSC_write_cb);
  MSC.onStartStop(MSC_startstop_cb);
  MSC.mediaPresent(true);
  MSC.begin(SPIFFS_Blocks, 512); }

#endif

// =======================================================================================================

static uint8_t I2C_Scan(TwoWire &Wire, const char *Title)
{ Serial.printf(Title);
  uint32_t Time=millis();
  uint8_t I2Cdev=0;
  for(uint8_t Addr=0x08; Addr<=0x77; Addr++)
  { delay(1);
    Wire.beginTransmission(Addr);
    if(Wire.endTransmission()==0)
    { Serial.printf(" 0x%02X", Addr); I2Cdev++; }
  }
  Time=millis()-Time;
  Serial.printf(" %d devices (%dms)\n", I2Cdev, Time);
  return I2Cdev; }

static uint8_t I2C_Read(TwoWire &Wire, uint8_t Addr, uint8_t Reg, uint8_t *Data, uint8_t Len, uint8_t Wait)
{ // Serial.printf("I2C_Read(%d, x%02X, x%02X, , [%d], %dms)\n", Bus, Addr, Reg, Len, Wait);
  Wire.beginTransmission(Addr);
  int Ret=Wire.write(Reg); if(Ret!=1) { Wire.endTransmission(true); return 0xD; }
  Ret=Wire.endTransmission(false); if(Ret) return Ret;   // return non-zero on error
  Ret=Wire.requestFrom(Addr, Len);                       // returns the number of bytes returned from the device
  // if(Ret!=Len) Serial.printf("I2C_Read(, x%02X, x%02X, ...) %d=>%d\n", Addr, Reg, Len, Ret);
  if(Ret==Len) Ret=0;
          else Ret=0xE;
  for(uint8_t Idx=0; Idx<Len; Idx++)
  { int Byte=Wire.read(); if(Byte<0) { Ret=0xF; break; }
    Data[Idx]=Byte; }
  // Serial.printf("I2C_Read() => %d:%d [%d]\n", Ret, Idx, Len);
  return Ret; }

static uint8_t I2C_Write(TwoWire &Wire, uint8_t Addr, uint8_t Reg, uint8_t *Data, uint8_t Len, uint8_t Wait)
{ Wire.beginTransmission(Addr);
  int Ret=Wire.write(Reg); if(Ret!=1) { Wire.endTransmission(true); return 0xD; }
  uint8_t Idx=0;
  for( ; Idx<Len; Idx++)
  { Ret=Wire.write(Data[Idx]); if(Ret!=1) break; }
  Ret=Wire.endTransmission();
  return Ret; }

uint8_t I2C_Read(uint8_t Bus, uint8_t Addr, uint8_t Reg, uint8_t *Data, uint8_t Len, uint8_t Wait)
{ if(Bus!=0) return 0xB;
  if(!xSemaphoreTake(I2C_Mutex, 50)) return 0xA;
  uint8_t Ret=I2C_Read(Wire, Addr, Reg, Data, Len, Wait);
  xSemaphoreGive(I2C_Mutex);
  // Serial.printf("I2C_Read(%d, x%02X, x%02X, , [%d], ) => %d\n", Bus, Addr, Reg, Len, Ret);
  return Ret; }

uint8_t I2C_Write(uint8_t Bus, uint8_t Addr, uint8_t Reg, uint8_t *Data, uint8_t Len, uint8_t Wait)
{ if(Bus!=0) return 0xB;
  if(!xSemaphoreTake(I2C_Mutex, 50)) return 0xA;
  uint8_t Ret=I2C_Write(Wire, Addr, Reg, Data, Len, Wait);
  xSemaphoreGive(I2C_Mutex);
  return Ret; }

uint8_t I2C_Restart(uint8_t Bus)
{ if(Bus!=0) return 0xB;
  if(!xSemaphoreTake(I2C_Mutex, 100)) return 0xA;
  Wire.end(); Wire.begin(I2C_PinSDA, I2C_PinSCL, (uint32_t)400000);
  xSemaphoreGive(I2C_Mutex);
  return 0; }

// =======================================================================================================

#ifdef WITH_XPOWERS
XPowersLibInterface *PMU = 0;
#endif

#ifdef WITH_AXP
AXP20X_Class AXP;
#endif

uint8_t PowerMode = 2;                       // 0=sleep/minimal power, 1=comprimize, 2=full power

#ifdef Reset_Pin
static void RESET_ON(bool ON=1) { digitalWrite(Reset_Pin, !ON); }
static void RESET_Init(void)    { pinMode(Reset_Pin, OUTPUT); RESET_ON(0); }
#endif

#ifdef Vext_PinEna
static void Vext_Init(void) {  pinMode(Vext_PinEna, OUTPUT); }
static void Vext_ON(bool ON=1) { digitalWrite(Vext_PinEna, ON); }
#endif

// =======================================================================================================

#ifdef WITH_THINKNODE_M5
static PCA9557 IOexpand(0x18, &Wire);

static void PCA_Init(void)
{ IOexpand.pinMode(PCA_PinEPD, OUTPUT);
  IOexpand.pinMode(PCA_PinIO, OUTPUT);
  IOexpand.digitalWrite(PCA_PinEPD, HIGH);
  IOexpand.digitalWrite(PCA_PinIO, HIGH);

  IOexpand.pinMode(PCA_PinRED, OUTPUT);      // red LED, when LOW then it flashes when connected to USB
  IOexpand.pinMode(PCA_PinPWR, OUTPUT);      // when this is high then red LED is either dim or flashing when connected to USB ?
  IOexpand.pinMode(PCA_PinBLUE, OUTPUT);     // blue LED, HIGH active
  IOexpand.digitalWrite(PCA_PinRED, LOW);
  IOexpand.digitalWrite(PCA_PinPWR, LOW);
  IOexpand.digitalWrite(PCA_PinBLUE, LOW); }

static void PCA_LED_Blue(bool ON=1, int Wait=10)
{ if(!xSemaphoreTake(I2C_Mutex, Wait)) return;
  IOexpand.digitalWrite(PCA_PinBLUE, ON);
  xSemaphoreGive(I2C_Mutex); }

static void PCA_LED_Red(bool ON=1, int Wait=10)
{ if(!xSemaphoreTake(I2C_Mutex, Wait)) return;
  IOexpand.digitalWrite(PCA_PinPWR, ON);
  xSemaphoreGive(I2C_Mutex); }

#endif

static uint8_t  LED_OGN_RX_FlashON    = 0;
static uint8_t  LED_OGN_RX_FlashLen   = 0;
static uint32_t LED_OGN_RX_FlashStart = 0;

static uint8_t  LED_OGN_TX_FlashON    = 0;
static uint8_t  LED_OGN_TX_FlashLen   = 0;
static uint32_t LED_OGN_TX_FlashStart = 0;

void LED_OGN_RX(uint8_t msLong) { LED_OGN_RX_FlashLen += msLong; }
void LED_OGN_TX(uint8_t msLong) { LED_OGN_TX_FlashLen += msLong; }

void OGN_LED_Flash(void)
{ uint32_t Now = millis();
#ifdef WITH_THINKNODE_M5
  if(LED_OGN_RX_FlashON)
  { uint32_t Time = Now-LED_OGN_RX_FlashStart;
    if(Time>=LED_OGN_RX_FlashLen)
    { PCA_LED_Blue(0);
      LED_OGN_RX_FlashLen=0;
      LED_OGN_RX_FlashON=0; }
  }
  else if(LED_OGN_RX_FlashLen)
  { PCA_LED_Blue(1);
    LED_OGN_RX_FlashStart=Now;
    LED_OGN_RX_FlashON=1; }

  if(LED_OGN_TX_FlashON)
  { uint32_t Time = Now-LED_OGN_TX_FlashStart;
    if(Time>=LED_OGN_TX_FlashLen)
    { PCA_LED_Red(0);
      LED_OGN_TX_FlashLen=0;
      LED_OGN_TX_FlashON=0; }
  }
  else if(LED_OGN_TX_FlashLen)
  { PCA_LED_Red(1);
    LED_OGN_TX_FlashStart=Now;
    LED_OGN_TX_FlashON=1; }
#endif
}

// =======================================================================================================

#if defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)

#ifdef WITH_ODID_RX
const  uint8_t  TFT_Pages      = 11;      // include the Remote ID counters page
#else
const  uint8_t  TFT_Pages      = 10;      // number of LCD pages
#endif
static uint8_t  TFT_Page       = 0;       // page currently on display
static uint8_t  TFT_PageChange = 0;       // signal the page has been changed
static uint32_t TFT_IDScrollTick=0;
static const uint32_t TFT_IDScrollPeriod=2000; // [ms] advance the ID page's information list
#if defined(WITH_ESP32) && defined(Button_Pin)
static bool TFT_AcftTypeSelect=0;
static bool TFT_AcftTypeSaveFailed=0;
static uint8_t TFT_AcftTypeCandidate=0;
static bool TFT_TxPowerSelect=0;
static bool TFT_TxPowerSaveFailed=0;
static uint8_t TFT_TxPowerCandidate=0;
static const int8_t TFT_TxPowerLevels[3]={10,14,22};
static uint8_t TFT_TxPowerChoice(int8_t Power)
{ uint8_t Choice=0;
  int16_t Best=abs((int)Power-TFT_TxPowerLevels[0]);
  for(uint8_t Idx=1; Idx<3; Idx++)
  { int16_t Diff=abs((int)Power-TFT_TxPowerLevels[Idx]);
    if(Diff<Best) { Best=Diff; Choice=Idx; } }
  return Choice; }
#endif
#if defined(WITH_LORAWAN) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735)
static uint8_t  TFT_TTNView    = 0;       // 0=status, 1=replace confirmation, 2=QR, 3=error
static uint8_t  TFT_TTNLastRegisterStatus=0xFF;
#endif
static uint8_t  TFT_PageOFF    = 0;       // Backlight to be OFF
static uint8_t  TFT_PanelOFF   = 0;       // TFT controller is sleeping
#ifdef WITH_TFT_DIM
static uint32_t TFT_PageActive = 0;       // [ms] last time the page was active (button pressed)
const  uint32_t TFT_PageTimeout = (uint32_t)60000*WITH_TFT_DIM;  // [ms] timeout to turn off the TFT backlight
#endif

static void TFT_NextPage(void)
{ TFT_Page++;
  if(TFT_Page>=TFT_Pages) TFT_Page=0;
  TFT_IDScrollReset();
  TFT_PageChange=1; }

#if defined(WITH_LORAWAN) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735)
static void TFT_TTNMakeAppKey(uint8_t *AppKey)
{ // Temporary prototype source: mix the existing radio/GPS random state with device/time state.
  uint64_t Seed=Random.Word+getUniqueID()+((uint64_t)millis()<<32);
  Seed+=((uint64_t)Random.GPS<<17)+Random.RX;
  if(!Seed) Seed=UINT64_C(0x9E3779B97F4A7C15);
  for(uint8_t Idx=0; Idx<16; Idx++)
  { if((Idx&7)==0) XorShift64(Seed);
    AppKey[Idx]=(uint8_t)(Seed>>(8*(Idx&7))); } }

static void TFT_TTNStartRegistration(void)
{ uint8_t AppKey[16];
  if(!Radio_LoRaWANReady())
  { TFT_TTNView=3; TFT_PageChange=1; return; }
  TFT_TTNMakeAppKey(AppKey);
  if(!TFT_LoRaWANBuildQR(AppKey) || !Radio_LoRaWANRegister(AppKey))
    TFT_TTNView=3;
  else
  { TFT_TTNView=2;
    TFT_TTNLastRegisterStatus=0xFF; }
  TFT_PageChange=1; }
#endif

static int TFT_DrawPage(const GPS_Position *GPS)
{ // Serial.printf("TFT_DrawPage() TFT_Page:%d TFT_PageChange:%d\n", TFT_Page, TFT_PageChange);
  if(TFT_Page==1)
  {
#if defined(WITH_ESP32) && defined(Button_Pin)
    if(TFT_AcftTypeSelect)
      return TFT_DrawID(0, TFT_AcftTypeCandidate, TFT_AcftTypeSaveFailed);
#endif
    return TFT_DrawID(); }
  if(TFT_Page==2) return TFT_DrawSat(GPS);
  if(TFT_Page==3)
  {
#if defined(WITH_ESP32) && defined(Button_Pin)
    if(TFT_TxPowerSelect)
      return TFT_DrawRF(TFT_TxPowerLevels[TFT_TxPowerCandidate], TFT_TxPowerSaveFailed);
#endif
    return TFT_DrawRF(); }
#ifdef WITH_ST7789
  if(TFT_Page==4) return TFT_DrawSatMap();
#else
  if(TFT_Page==4) return TFT_DrawRFcounts();
#endif
  if(TFT_Page==5) return TFT_DrawLookout();
  if(TFT_Page==9) return TFT_DrawNetwork();
#ifdef WITH_ODID_RX
  if(TFT_Page==10) return TFT_DrawODIDcounts();
#endif
#if defined(WITH_LORAWAN) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735)
  if(TFT_Page==7)
  { if(TFT_TTNView==1) return TFT_DrawLoRaWANConfirm();
    if(TFT_TTNView==2)
    { uint8_t Status=Radio_LoRaWANRegisterStatus();
      const char *Text=Status==2 ? "KEY SAVED" : Status==3 ? "SAVE FAILED" : "SAVING KEY";
      return TFT_DrawLoRaWANQR(Text); }
    if(TFT_TTNView==3) return TFT_DrawLoRaWANSetupError(); }
#endif
  if(TFT_Page==7) return TFT_DrawLoRaWAN(GPS);
  if(!GPS) return TFT_DrawID();
  if(TFT_Page==6) return TFT_DrawBaro(GPS);
  if(TFT_Page==8) return TFT_DrawLog(GPS);
  return TFT_DrawGPS(GPS); }

static void TFT_SetPowerSave(uint8_t PageOFF)
{
  if(PageOFF)
  { if(!TFT_PanelOFF)
    { TFT_OFF();
      TFT_PanelOFF=1; }
    TFT_BL(0);
  }
  else
  { if(TFT_PanelOFF)
    { TFT_ON();
      TFT_PanelOFF=0;
      TFT_PageChange=1; }
    TFT_BL(128);
  }
}

#endif

#ifdef WITH_OLED

static const uint8_t OLED_Page_ID          = 0;
static const uint8_t OLED_Page_GPS         = 1;
static const uint8_t OLED_Page_SatSNR      = 2;
static const uint8_t OLED_Page_Baro        = 3;
static const uint8_t OLED_Page_RF          = 4;
static const uint8_t OLED_Page_RFcounts    = 5;
static const uint8_t OLED_Page_Power       = 6;
static const uint8_t OLED_Page_RelayOGN    = 7;
static const uint8_t OLED_Page_RelayADSL   = 8;
static const uint8_t OLED_Page_Compass     = 9;
const  uint8_t  OLED_Pages      = 10;      // number of OLED pages
static uint8_t  OLED_Page       = 0;       // page currently on display
static uint8_t  OLED_PageChange = 0;       // signal the page has been changed
static uint8_t  OLED_PageOFF    = 0;       // Backlight to be OFF
uint8_t         OLED_Rotate     = 0;       // rotate OLED by 180 degrees
#ifdef WITH_OLED_DIM
static uint32_t OLED_PageActive = 0;       // [ms] last time the page was active (button pressed)
const  uint32_t OLED_PageTimeout = (uint32_t)60000*WITH_OLED_DIM;  // [ms] timeout to turn off the TFT backlight
#endif

static void OLED_SetRotation(void)
{ OLED.setDisplayRotation(OLED_Rotate ? U8G2_R2 : U8G2_R0);
  OLED_PageChange=1; }

static bool OLED_PageAvailable(uint8_t Page)
{ switch(Page)
  { case OLED_Page_ID:
    case OLED_Page_GPS:
    case OLED_Page_SatSNR:
    case OLED_Page_RF:
    case OLED_Page_RFcounts:
    case OLED_Page_Power:
    case OLED_Page_RelayOGN:
    case OLED_Page_RelayADSL:
      return true;
    case OLED_Page_Compass:
#ifdef WITH_QMC63XX
      return HardwareStatus.Magn;
#else
      return false;
#endif
    case OLED_Page_Baro:
#if defined(WITH_BMP180) || defined(WITH_BMP280) || defined(WITH_MS5607) || defined(WITH_BME280) || defined(WITH_MS5611)
      return true;
#else
      return false;
#endif
    default:
      return false; } }

static void OLED_NextPage(void)
{ for(uint8_t Idx=0; Idx<OLED_Pages; Idx++)
  { OLED_Page++;
    if(OLED_Page>=OLED_Pages) OLED_Page=0;
    if(OLED_PageAvailable(OLED_Page)) break; }
  OLED_PageChange=1; }

static int OLED_DrawPage(const GPS_Position *GPS)
{ if(OLED_PageOFF) return 1;
  if(!OLED_PageAvailable(OLED_Page)) return 0;
  OLED.clearBuffer();
  switch(OLED_Page)
  { case OLED_Page_ID:        OLED_DrawID       (OLED.getU8g2(), GPS); break;
    case OLED_Page_GPS:       OLED_DrawGPS      (OLED.getU8g2(), GPS); break;
    case OLED_Page_SatSNR:    OLED_DrawSatSNR   (OLED.getU8g2(), GPS); break;
    case OLED_Page_Baro:      OLED_DrawBaro     (OLED.getU8g2(), GPS); break;
    case OLED_Page_RF:        OLED_DrawRF       (OLED.getU8g2(), GPS); break;
    case OLED_Page_RFcounts:  OLED_DrawRFcounts (OLED.getU8g2(), GPS); break;
    case OLED_Page_Power:     OLED_DrawPower    (OLED.getU8g2(), GPS); break;
    case OLED_Page_RelayOGN:  OLED_DrawRelayOGN (OLED.getU8g2(), GPS); break;
    case OLED_Page_RelayADSL: OLED_DrawRelayADSL(OLED.getU8g2(), GPS); break;
    case OLED_Page_Compass:   OLED_DrawCompass  (OLED.getU8g2(), GPS); break;
    default: return 0; }
  OLED_DrawStatusBar(OLED.getU8g2(), GPS);
  if(xSemaphoreTake(I2C_Mutex, 50))
  { OLED.sendBuffer();
    xSemaphoreGive(I2C_Mutex); }
  return 1; }

#endif

// =======================================================================================================
// ADC to sense battery voltage

#ifdef BATT_ADC_CHANNEL
static esp_adc_cal_characteristics_t *ADC_characs =
        (esp_adc_cal_characteristics_t *)calloc(1, sizeof(esp_adc_cal_characteristics_t));
static const adc1_channel_t ADC_Chan_Batt = BATT_ADC_CHANNEL;  // ADC1_CHANNEL_0 for GPIO 1 or ADC1_CHANNEL_3 for GPIO 4
// #else
// static const adc1_channel_t ADC_Chan_Batt = ADC1_CHANNEL_7; // ADC channel #7 is GPIO35
static const adc_atten_t ADC_atten = ADC_ATTEN_DB_11;
static const adc_unit_t ADC_unit = ADC_UNIT_1;
#define ADC_Vref 1100

static int ADC_Init(void)
{ // if (esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_TP) == ESP_OK) // Check TP is burned into eFuse
  // if (esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_VREF) == ESP_OK) // Check Vref is burned into eFuse
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(ADC_Chan_Batt, ADC_atten);
  esp_adc_cal_value_t val_type = esp_adc_cal_characterize(ADC_unit, ADC_atten, ADC_WIDTH_BIT_12, ADC_Vref, ADC_characs); // calibrate ADC1
#ifdef ADC_BattSenseEna
  pinMode(ADC_BattSenseEna, OUTPUT);
  digitalWrite(ADC_BattSenseEna, LOW);
#endif
  return 0; }
#endif // BATT_ADC_CHANNEL

#ifdef ADC_BattSenseEna
static void BatterySenseEnable(bool ON=1) { digitalWrite(ADC_BattSenseEna, ON); }
#endif

uint16_t BatterySense(int Samples)  // [mV] read battery voltage from power-control chip or from an ADC channel
{
  uint16_t Volt=0;
#ifdef WITH_XPOWERS
  if(!xSemaphoreTake(I2C_Mutex, 25)) return 0;
  if(PMU) Volt=PMU->getBattVoltage();
  xSemaphoreGive(I2C_Mutex);
  return Volt;
#endif
#ifdef WITH_AXP
  if(!xSemaphoreTake(I2C_Mutex, 25)) return 0;
  if(HardwareStatus.AXP192 || HardwareStatus.AXP202) Volt= AXP.getBattVoltage();
  xSemaphoreGive(I2C_Mutex);
  return Volt;
#endif

#ifdef ADC_BattSenseEna
  digitalWrite(ADC_BattSenseEna, HIGH);
  delay(1);
#endif

#ifdef BATT_ADC_CHANNEL
  uint32_t RawVoltage=0;
  for( int Idx=0; Idx<Samples; Idx++)
  { RawVoltage += adc1_get_raw(ADC_Chan_Batt); }
  RawVoltage = (RawVoltage)/Samples;

  Volt = (uint16_t)esp_adc_cal_raw_to_voltage(RawVoltage, ADC_characs);
#endif // BATT_ADC_CHANNEL

#ifdef BATT_ADC_RATIO
  Volt = Volt*BATT_ADC_RATIO;
#else
  Volt = Volt*2;
#endif

#ifdef BATT_ADC_BIAS
  if(Volt>=BATT_ADC_BIAS) Volt-=BATT_ADC_BIAS;
#else
  const uint16_t Bias = 50;  // apparently, there is 80mV bias in the battery voltage measurement
  if(Volt>=Bias) Volt-=Bias;
#endif
#ifdef ADC_BattSenseEna
  digitalWrite(ADC_BattSenseEna, LOW);
#endif
  // Serial.printf("BatterySense(%d) => %d\n", Samples, Volt);
  return Volt; } // [mV]

// =======================================================================================================

#if defined(Button1_Pin) && defined(WITH_EPAPER)   // middle button on ThinkNode-M5: traffic map range
static Button2 RangeButton(Button1_Pin);

static void RangeButton_Single(Button2 Butt)
{ EPD_TrafficRange_Next(); }

static void RangeButton_Init(void)
{ pinMode(Button1_Pin, INPUT);
  RangeButton.setLongClickTime(2000);
  RangeButton.setClickHandler(RangeButton_Single); }
#endif

// =======================================================================================================

#if defined(WITH_SD) && defined(WITH_LOOKOUT)

static FILE *DDB_File = 0;
static uint32_t DDB_NextScan = 0;
static uint32_t DDB_NextOpen = 0;
static const char *DDB_FileName = "/sdcard/ddb.csv";

static bool DDB_NeedLookup(void)
{ for(uint8_t Idx=0; Idx<Look.MaxTargets; Idx++)
  { const LookOut_Target *Tgt = Look.Target+Idx;
    if(Tgt->Alloc && Tgt->Call[0]==0) return true; }
  return false; }

static bool DDB_NeedID(uint32_t ID)
{ for(uint8_t Idx=0; Idx<Look.MaxTargets; Idx++)
  { const LookOut_Target *Tgt = Look.Target+Idx;
    if(!Tgt->Alloc) continue;
    if(Tgt->Call[0]) continue;
    if(Tgt->ID==ID) return true; }
  return false; }

static bool DDB_MatchLookout(const DDB_ID &ID)
{ const char *Call = ID.RegCall[0] ? ID.RegCall : ID.TailCall;
  if(Call[0]==0) return false;
  for(uint8_t Idx=0; Idx<Look.MaxTargets; Idx++)
  { LookOut_Target *Tgt = Look.Target+Idx;
    if(!Tgt->Alloc) continue;
    if(Tgt->Call[0]) continue;
    if(Tgt->ID!=ID.ID) continue;
    strncpy(Tgt->Call, Call, 10);
    Tgt->Call[10]=0;
    return true; }
  return false; }

static int DDB_Loop(uint16_t MaxLines=50)
{ char Line[128];
  uint32_t Now=millis();
  if(Now<DDB_NextScan) return 0;
  DDB_NextScan=Now+20;
  if(!DDB_NeedLookup())
  { if(DDB_File) { fclose(DDB_File); DDB_File=0; }
    return 0; }
  if(!SD_isMounted())
  { DDB_File=0;
    return 0; }
  if(DDB_File==0)
  { if(Now<DDB_NextOpen) return 0;
    DDB_File=fopen(DDB_FileName, "rt");
    if(DDB_File==0)
    { DDB_NextOpen=Now+30000;
      return 0; } }

  DDB_ID ID;
  uint16_t Count=0;
  for( ; Count<MaxLines; Count++ )
  { if(fgets(Line, sizeof(Line), DDB_File)==0)
    { fclose(DDB_File);
      DDB_File=0;
      DDB_NextScan=Now+1000;
      return Count; }
    if(ID.ReadID(Line)<=0) continue;
    if(!DDB_NeedID(ID.ID)) continue;
    if(ID.Read(Line)<=0) continue;
    if(DDB_MatchLookout(ID))
    { DDB_NextScan=Now+1000;
      return Count+1; } }
  return Count; }

#endif

// =======================================================================================================

#ifdef Button2_Pin                       // the "option" button, only on ThinkNode-M5
static Button2 OptButton(Button2_Pin);
static bool OptButton_isPressed(void) { return digitalRead(Button2_Pin)==0; }

static void OptButton_Single(Button2 Butt) // callback when a single press on the button
{ AlarmThresh++;
  if(AlarmThresh>4) AlarmThresh=0; }

static void OptButton_Init(void)
{ pinMode(Button2_Pin, INPUT);
  OptButton.setLongClickTime(2000);
  OptButton.setClickHandler(OptButton_Single);
  // OptButton.setDoubleClickHandler(OptButton_Double);
  // OptButton.setLongClickDetectedHandler(OptButton_Long);
}
#endif

static void PrimaryButton_Single(void)
{
#if defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)
#if defined(WITH_ESP32) && defined(Button_Pin)
  if(TFT_AcftTypeSelect)
  { TFT_AcftTypeCandidate=(TFT_AcftTypeCandidate+1)&0x0F;
    TFT_AcftTypeSaveFailed=0;
    TFT_PageChange=1;
#ifdef WITH_TFT_DIM
    TFT_PageActive=millis();
#endif
    TFT_SetPowerSave(0);
    return; }
  if(TFT_TxPowerSelect)
  { TFT_TxPowerCandidate=(TFT_TxPowerCandidate+1)%3;
    TFT_TxPowerSaveFailed=0;
    TFT_PageChange=1;
#ifdef WITH_TFT_DIM
    TFT_PageActive=millis();
#endif
    TFT_SetPowerSave(0);
    return; }
#endif
  if(TFT_PageOFF)
  { TFT_PageOFF=0;
    TFT_PageChange=1; }
#if defined(WITH_LORAWAN) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735)
  else if(TFT_Page==7 && TFT_TTNView)
  { TFT_TTNView=0;
    TFT_PageChange=1; }
#endif
  else
    TFT_NextPage();
  #ifdef WITH_TFT_DIM
  TFT_PageActive=millis();
  #endif
  TFT_SetPowerSave(0);
#endif
#ifdef WITH_OLED
  if(OLED_PageOFF)
    OLED_PageOFF=0;
  else
    OLED_NextPage();
  #ifdef WITH_OLED_DIM
  OLED_PageActive=millis();
  #endif
#endif
}

static void PrimaryButton_DisplayLong(void)
{
#ifdef WITH_OLED
  switch(OLED_Page)
  {
#ifdef WITH_QMC63XX
    case OLED_Page_Compass:
      Magn_CalibStart();
      OLED_PageChange=1;
      break;
#endif
    default:
      OLED_Rotate = !OLED_Rotate;
      OLED_SetRotation();
      break; }
  #ifdef WITH_OLED_DIM
  OLED_PageActive=millis();
  #endif
#endif
}

static void PrimaryButton_PowerOff(void)
{
#if defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)
  TFT.fillScreen(ST77XX_DARKBLUE);
  TFT.setTextColor(ST77XX_WHITE);
#if defined(WITH_ST7789) || defined(WITH_ILI9341)
  const char *Msg1 = "Power";
  const char *Msg2 = "OFF";
  int16_t X1, Y1, X2, Y2;
  uint16_t W1, H1, W2, H2;
  TFT.setFont(&FreeMono18pt7b);
  TFT.setTextSize(1);
  TFT.getTextBounds((char *)Msg1, 0, 0, &X1, &Y1, &W1, &H1);
  TFT.getTextBounds((char *)Msg2, 0, 0, &X2, &Y2, &W2, &H2);
  int Gap = H1/2;
  int BlockH = H1+Gap+H2;
  int Top = (TFT.height()-BlockH)/2;
  TFT.setCursor((TFT.width()-W1)/2-X1, Top-Y1);
  TFT.print(Msg1);
  TFT.setCursor((TFT.width()-W2)/2-X2, Top+H1+Gap-Y2);
  TFT.print(Msg2);
#else
  TFT.setFont(0);
  TFT.setTextSize(2);
  TFT.setCursor(32, 32);
  TFT.print("Power-OFF");
#endif
  delay(200);
  TFT_BL(64);
  delay(50);
  TFT_BL(32);
  delay(50);
  TFT_BL(16);
  delay(50);
#endif
#ifdef WITH_POWERON_MEMORY
  Parameters.PowerON=0;
  Parameters.WriteToNVS();
  PowerMode=0;
  delay(1500);
#ifdef WITH_XPOWERS
  if(PMU)
  { PMU->shutdown();
    delay(1000); }
#endif
#ifdef WITH_AXP
  if(HardwareStatus.AXP192 || HardwareStatus.AXP202)
  { AXP.setPowerOutPut(AXP192_LDO2, AXP202_OFF);
    AXP.setPowerOutPut(AXP192_LDO3, AXP202_OFF);
    AXP.setPowerOutPut(AXP192_DCDC1, AXP202_OFF);
    AXP.shutdown();
    delay(1000); }
#endif
#endif
#ifdef WITH_SLEEP
  Parameters.PowerON=0;
  Parameters.WriteToNVS();
  PowerMode=0;
  delay(1500);
  Vext_ON(0);
#ifdef ADC_BattSenseEna
  BatterySenseEnable(0);
#endif
  esp_deep_sleep_start();
#endif // WITH_SLEEP
}

static void PrimaryButton_Long(void)
{
#if defined(WITH_ESP32) && defined(Button_Pin) && (defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341))
  if(TFT_Page==1 && TFT_AcftTypeSelect)
  { uint8_t PreviousType=Parameters.AcftType;
    Parameters.AcftType=TFT_AcftTypeCandidate;
    if(Parameters.WriteToNVS()==ESP_OK)
    { TFT_AcftTypeSelect=0;
      TFT_AcftTypeSaveFailed=0;
      TFT_IDScrollReset(); }
    else
    { Parameters.AcftType=PreviousType;
      TFT_AcftTypeSaveFailed=1; }
    TFT_PageChange=1;
#ifdef WITH_TFT_DIM
    TFT_PageActive=millis();
#endif
    TFT_SetPowerSave(0);
    return; }
  if(TFT_Page==3 && TFT_TxPowerSelect)
  { int8_t PreviousPower=Parameters.TxPower;
    Parameters.TxPower=TFT_TxPowerLevels[TFT_TxPowerCandidate];
    if(Parameters.WriteToNVS()==ESP_OK)
    { TFT_TxPowerSelect=0;
      TFT_TxPowerSaveFailed=0; }
    else
    { Parameters.TxPower=PreviousPower;
      TFT_TxPowerSaveFailed=1; }
    TFT_PageChange=1;
#ifdef WITH_TFT_DIM
    TFT_PageActive=millis();
#endif
    TFT_SetPowerSave(0);
    return; }
#endif
#if defined(WITH_LORAWAN) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735)
  if(TFT_Page==7 && TFT_TTNView==1)
  { TFT_TTNStartRegistration();
    return; }
#endif
#ifdef WITH_OLED
  PrimaryButton_DisplayLong();
#else
  PrimaryButton_PowerOff();
#endif
}

#ifdef Button_Pin                       // primary button to switch display pages
static Button2 Button(Button_Pin);
static bool Button_isPressed(void) { return digitalRead(Button_Pin)==0; }

#if defined(WITH_LORAWAN_DEBUG) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735) && defined(WITH_LORAWAN)
static void Button_PressedDebug(Button2 Butt)
{ Serial.printf("TTN button press clicks=%u page=%u view=%u\n",
                Butt.getNumberOfClicks(), TFT_Page, TFT_TTNView); }
#endif

static void Button_Single(Button2 Butt) // callback when a single press on the button
{
#if defined(WITH_LORAWAN_DEBUG) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735) && defined(WITH_LORAWAN)
  Serial.printf("TTN button single page=%u view=%u\n", TFT_Page, TFT_TTNView);
#endif
  PrimaryButton_Single(); }

static void Button_Double(Button2 Butt)
{
#if defined(WITH_ESP32) && defined(Button_Pin) && (defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341))
  if(TFT_Page==1)
  { if(!TFT_AcftTypeSelect)
    { TFT_AcftTypeSelect=1;
      TFT_AcftTypeSaveFailed=0;
      TFT_AcftTypeCandidate=Parameters.AcftType;
      TFT_IDScrollReset(); }
    TFT_PageOFF=0;
    TFT_PageChange=1;
#ifdef WITH_TFT_DIM
    TFT_PageActive=millis();
#endif
    TFT_SetPowerSave(0);
    return; }
  if(TFT_Page==3)
  { if(!TFT_TxPowerSelect)
    { TFT_TxPowerSelect=1;
      TFT_TxPowerSaveFailed=0;
      TFT_TxPowerCandidate=TFT_TxPowerChoice(Parameters.TxPower); }
    TFT_PageOFF=0;
    TFT_PageChange=1;
#ifdef WITH_TFT_DIM
    TFT_PageActive=millis();
#endif
    TFT_SetPowerSave(0);
    return; }
#endif
#if defined(Button_Pin) && (defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)) && !defined(WITH_ST7789)
  if(TFT_Page==4)
  { for(uint8_t Idx=0; Idx<8; Idx++) RxProc_Count[Idx]=0;
    TFT_PageOFF=0;
    TFT_PageChange=1;
#ifdef WITH_TFT_DIM
    TFT_PageActive=millis();
#endif
    TFT_SetPowerSave(0);
    return; }
#endif
#if defined(WITH_LORAWAN) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735)
#ifdef WITH_LORAWAN_DEBUG
  Serial.printf("TTN button double page=%u off=%u view=%u ready=%u hasKey=%u\n",
                TFT_Page, TFT_PageOFF, TFT_TTNView,
                Radio_LoRaWANReady(), Radio_LoRaWANHasAppKey());
#endif
  if(TFT_Page!=7) return;
  if(TFT_PageOFF)
  { TFT_PageOFF=0;
    TFT_PageChange=1; }
  else if(TFT_TTNView==0)
  { if(!Radio_LoRaWANReady())
    { TFT_TTNView=3; TFT_PageChange=1; }
    else if(Radio_LoRaWANHasAppKey())
    { TFT_TTNView=1; TFT_PageChange=1; }
    else
      TFT_TTNStartRegistration(); }
  #ifdef WITH_TFT_DIM
  TFT_PageActive=millis();
  #endif
  TFT_SetPowerSave(0);
#endif
}

static void Button_Long(Button2 Butt)
{ PrimaryButton_Long(); }

static void Button_Init(void)
{ pinMode(Button_Pin, INPUT);
  Button.setLongClickTime(2000);
  // The default 300 ms gap is short for a deliberate two-press gesture.
  Button.setDoubleClickTime(600);
#if defined(WITH_LORAWAN_DEBUG) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735) && defined(WITH_LORAWAN)
  Button.setPressedHandler(Button_PressedDebug);
#endif
  Button.setClickHandler(Button_Single);
  Button.setDoubleClickHandler(Button_Double);
  Button.setLongClickDetectedHandler(Button_Long); }
#endif // Button_Pin

#ifdef WITH_POWERON_MEMORY
static void PMU_ButtonPress(bool &ShortPress, bool &LongPress)
{ ShortPress=false; LongPress=false;
#ifdef WITH_XPOWERS
  if(!PMU) return;
  if(!xSemaphoreTake(I2C_Mutex, 10)) return;
  PMU->getIrqStatus();
  ShortPress = PMU->isPekeyShortPressIrq();
  LongPress  = PMU->isPekeyLongPressIrq();
  PMU->clearIrqStatus();
  xSemaphoreGive(I2C_Mutex);
  return;
#endif
#ifdef WITH_AXP
  if(!HardwareStatus.AXP192 && !HardwareStatus.AXP202) return;
  // if(!xSemaphoreTake(I2C_Mutex, 10)) return;
  uint8_t Addr = HardwareStatus.AXP192 ? AXP192_SLAVE_ADDRESS : AXP202_SLAVE_ADDRESS;
  uint8_t Reg  = HardwareStatus.AXP192 ? AXP192_INTSTS3       : AXP202_INTSTS3;
  uint8_t IRQ3a=0, IRQ3b=0;
  if(I2C_Read(0, Addr, Reg, &IRQ3a, 1)==0 &&
     I2C_Read(0, Addr, Reg, &IRQ3b, 1)==0)
  { uint8_t IRQ3 = IRQ3a & IRQ3b;
    LongPress  = (IRQ3&0x01)!=0;
    ShortPress = (IRQ3&0x02)!=0;
    if(IRQ3&0x03) AXP.clearIRQ(); }
  // xSemaphoreGive(I2C_Mutex);
  return;
#endif
}
#endif // WITH_POWERON_MEMORY

#ifdef WITH_POWERON_MEMORY
static bool PMU_PowerOnByExternal(void)
{
#ifdef WITH_XPOWERS
  if(HardwareStatus.AXP210 && PMU)
  { XPowersAXP2101 *AXP210 = static_cast<XPowersAXP2101 *>(PMU);
    return AXP210->isVbusInsertOnSource(); }
#endif
#ifdef WITH_AXP
  if(HardwareStatus.AXP192 || HardwareStatus.AXP202)
  { uint8_t PwrStatus = 0;
    uint8_t Addr = HardwareStatus.AXP192 ? AXP192_SLAVE_ADDRESS : AXP202_SLAVE_ADDRESS;
    if(I2C_Read(0, Addr, AXP202_STATUS, &PwrStatus, 1)==0)
      return (PwrStatus&1)!=0; }
#endif
  return false; }

static void PMU_ApplyPowerOnMemory(void)
{ bool ExtPwrON = PMU_PowerOnByExternal();
  Serial.println(ExtPwrON ? "Power-ON by ext. power" : "Power-ON by the button");
  if(ExtPwrON)
  {
    if(!Parameters.PowerON)
    {
#ifdef WITH_XPOWERS
      if(PMU) PMU->shutdown();
#endif
#ifdef WITH_AXP
      if(HardwareStatus.AXP192 || HardwareStatus.AXP202)
      { AXP.setPowerOutPut(AXP192_LDO2, AXP202_OFF);
        AXP.setPowerOutPut(AXP192_LDO3, AXP202_OFF);
        AXP.setPowerOutPut(AXP192_DCDC1, AXP202_OFF);
        AXP.shutdown(); }
#endif
      delay(1000);
    }
  }
  else
  { if(!Parameters.PowerON)
    { Parameters.PowerON=1;
      Parameters.WriteToNVS(); }
  }
}
#endif // WITH_POWERON_MEMORY

// =======================================================================================================

FlashParameters Parameters;  // parameters stored in Flash: address, aircraft type, etc.

// =======================================================================================================
// CONSole UART

#ifdef WITH_BT_SPP
static BluetoothSerial BTserial;
#endif

void CONS_UART_Write(char Byte) // write byte to the console (USB serial port)
{ Serial.write(Byte);
#ifdef WITH_BT4_SPP
  BT_SPP_Write(Byte);
#endif
#ifdef WITH_BT_SPP
  BTserial.write(Byte);
#endif
}

int  CONS_UART_Free(void)
{ return Serial.availableForWrite(); }

bool CONS_UART_isConnected(void)
{ return true; }

#ifdef WITH_BLE_SPP
bool BLE_isConnected(void)
{ return BLE_SPP_isConnected; }

void BLE_UART_Write(char Byte)
{ BLE_SPP_Write(Byte); }

int BLE_UART_Free(void)
{ return BLE_SPP_TxFIFO.Free(); }
#endif

int  CONS_UART_Read (uint8_t &Byte)
{ int Ret=Serial.read(); if(Ret>=0) { Byte=Ret; return 1; }
#ifdef WITH_BT4_SPP
  Ret=BT_SPP_Read(Byte); if(Ret>0) { return 1; }
#endif
#ifdef WITH_BT_SPP
  Ret=BTserial.read(); if(Ret>=0) { Byte=Ret; return 1; }
#endif
  return 0; }

// =======================================================================================================

#ifdef GPS_PinPPS
uint32_t PPS_Intr_msTime = 0;   // [ms] xTaskGetTickCount() counter at the time of the PPS
uint32_t PPS_Intr_usTime = 0;   // [us] micros() counter at the time of the PPS

uint32_t PPS_usPrecTime  = 0;   // [1/16us] precise time of the PPS
uint32_t PPS_usTimeRMS   = 0;   // [1/4us]  precise PPS time residue time error RMS

uint32_t PPS_Intr_usFirst= 0;   // [us] micros() counter at the first interrupt in a series
uint32_t PPS_Intr_Count  = 0;   // [count] good PPS interrupts in the series
uint32_t PPS_Intr_Missed = 0;   // [count] missed PPS interrupts

 int32_t PPS_usPeriodErr = 0;   // [1/16us] PPS period average systematic error
uint32_t PPS_usPeriodRMS = 0;   // [(1/4us)^2] mean square of statistical error

const uint32_t PPS_usPeriod = 1000000;  // [usec] expected PPS period = 1sec = 10000000usec

static void IRAM_ATTR PPS_Intr(void *Context)
{ uint32_t usTime = micros();                                     // [usec] usec-clock at interrupt time
  uint32_t msTime = xTaskGetTickCount();                          // [msec] mses-clock at interrupt time
  uint32_t usDelta = usTime - PPS_Intr_usTime;                    // difference from the previous PPS
  PPS_Intr_usTime = usTime;                                       // [usec]
  PPS_Intr_msTime = msTime;                                       // [ms]
  uint32_t Cycles = (usDelta+PPS_usPeriod/2)/PPS_usPeriod;        // how many PPS periods past
   int32_t usResid = usDelta-Cycles*PPS_usPeriod;                 // [usec]
  if(Cycles>0 && Cycles<=10 && abs(usResid)<Cycles*500)           // condition to accept the PPS edge
  { int32_t ResidErr = (usResid<<4)-PPS_usPeriodErr;              // [1/16us]
    if(Cycles>1) ResidErr/=Cycles;
    PPS_usPeriodErr += (ResidErr+2)>>2;                           // [1/16us] average the PPS period error
    uint32_t ErrSqr = ResidErr*ResidErr;
    if(PPS_Intr_Count)                                            // if not the first edge in the series
    { PPS_usPrecTime += ((PPS_usPeriod<<4)+PPS_usPeriodErr)*Cycles;  // [1/16us] forcast the PPS time to the current PPS
      PPS_usPeriodRMS += ((int32_t)((ErrSqr>>4)-PPS_usPeriodRMS)+2)>>2;
      int32_t usTimeErr = (usTime<<4)-PPS_usPrecTime;                // [1/16us] difference between current PPs and the forecast
      PPS_usPrecTime += (usTimeErr+2)>>2;                            // [1/16us]
      uint32_t ErrSqr = usTimeErr*usTimeErr;
      PPS_usTimeRMS += ((int32_t)((ErrSqr>>4)-PPS_usTimeRMS)+2)>>2; }
    else                                                          // if this was the very first edge in the series
    { PPS_usPrecTime  = PPS_Intr_usTime<<4;
      PPS_usTimeRMS   = 4<<4;
      PPS_usPeriodErr = ResidErr;
      PPS_usPeriodRMS = 4<<4; }                                   // set statistical error RMS to 2 usec
    PPS_Intr_Count += Cycles;
    PPS_Intr_Missed+= Cycles-1; }                                 // count PPS cycles
  else                                                            // if edge is not accepted
  { PPS_Intr_Count=0;                                             // then we start all from scratch
    PPS_Intr_Missed=0;
    PPS_Intr_usFirst= usTime; }
}

int PPS_Print(char *Line)
{ int Len=0;
  uint32_t msTime = millis();
  uint32_t PPSage = msTime-PPS_Intr_msTime;                         // [ms] time since the last PPS interrupt
  uint32_t UTC    = GPS_TimeSync.UTC;                               // [sec] time since last ref. UTC
  uint32_t UTCage = msTime-GPS_TimeSync.sysTime;                    // [ms] time since last ref. UTC
  // Serial.printf("PPS: PPSage:%u UTCage:%u [ms] UTC:%u", PPSage, UTCage, UTC);
  PPSage -= UTCage;                                                 //
  PPSage += 500;
  UTC -= PPSage/1000;
  // Serial.printf(" => PPSage:%u UTC:%u\n", PPSage, UTC);
  if(PPS_Intr_Count>=10 && PPSage<=20000)
    Len=sprintf(Line, "SatPPS: %08X:%08X/16MHz/%3.1fus %+3.1fppm %3.1fus %ds",
              UTC, PPS_usPrecTime,
              (1.0/4)*IntSqrt(PPS_usTimeRMS),
              (-1.0/16)*PPS_usPeriodErr, (1.0/4)*IntSqrt(PPS_usPeriodRMS),
              PPS_Intr_Count );
  return Len; }
#endif

// move to the specific pin-defnition file
// #define GPS_UART    UART_NUM_1      // UART for GPS
// const int GPS_PinTx  = GPIO_NUM_12;
// const int GPS_PinRx  = GPIO_NUM_34;
// const int GPS_PinPPS = GPIO_NUM_37;

int   GPS_UART_Full         (void)          { size_t Full=0; uart_get_buffered_data_len(GPS_UART, &Full); return Full; }
int   GPS_UART_Read         (uint8_t &Byte) { return uart_read_bytes  (GPS_UART, &Byte, 1, 0); }  // should be buffered and non-blocking
int   GPS_UART_Read(uint8_t *Data, int Max) { return uart_read_bytes  (GPS_UART, Data, Max, 0); }
void  GPS_UART_Write        (char     Byte) {        uart_write_bytes (GPS_UART, &Byte, 1);    }  // should be buffered and blocking
void  GPS_UART_Flush        (int MaxWait  ) {        uart_wait_tx_done(GPS_UART, MaxWait);     }
void  GPS_UART_SetBaudrate  (int BaudRate ) {        uart_set_baudrate(GPS_UART, BaudRate);    }

#ifdef GPS_PinPPS
bool GPS_PPS_isOn(void) { return gpio_get_level((gpio_num_t)GPS_PinPPS); }
#endif
#ifdef GPS_PinEna
void GPS_DISABLE(void) { digitalWrite(GPS_PinEna, LOW); }
void GPS_ENABLE (void) { digitalWrite(GPS_PinEna, HIGH); }
#endif

static void GPS_UART_Init(int BaudRate=115200)
{
#ifdef GPS_PinPPS
  // gpio_set_direction((gpio_num_t)GPS_PinPPS, GPIO_MODE_INPUT);
  gpio_config_t PinConf = { };
  PinConf.intr_type    = GPIO_INTR_POSEDGE;    // Interrupt on rising edge
  PinConf.mode         = GPIO_MODE_INPUT;      // Set as input
  PinConf.pin_bit_mask = (1ULL << GPS_PinPPS); // Select pin
  PinConf.pull_down_en = (gpio_pulldown_t)0;   // Disable pull-down
  PinConf.pull_up_en   = (gpio_pullup_t)0;     // Disable pull-up
  gpio_config(&PinConf);
  gpio_install_isr_service(0);                 // default flags, but what could it be ?
  gpio_isr_handler_add((gpio_num_t)GPS_PinPPS, PPS_Intr, 0);   // the last arg. is context which can be passed to the interrupt handl$#endif
#endif
#ifdef GPS_PinEna
  pinMode(GPS_PinEna, OUTPUT);
  GPS_ENABLE();
#endif
  uart_config_t GPS_UART_Config =
  { baud_rate : BaudRate,
    data_bits : UART_DATA_8_BITS,
    parity    : UART_PARITY_DISABLE,
    stop_bits : UART_STOP_BITS_1,
    flow_ctrl : UART_HW_FLOWCTRL_DISABLE,
    rx_flow_ctrl_thresh: 0,
    use_ref_tick: 0
  };
  uart_param_config  (GPS_UART, &GPS_UART_Config);
  uart_set_pin       (GPS_UART, GPS_PinTx, GPS_PinRx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

  uart_driver_install(GPS_UART, 512, 512, 0, 0, 0);
  uart_set_rx_full_threshold(GPS_UART, 32); }

// =======================================================================================================

#ifdef LED_PCB_Pin
static void LED_PCB_Init(void)  { pinMode(LED_PCB_Pin, OUTPUT); }
#ifdef LED_PCB_Inv
       void LED_PCB_On(bool ON) { digitalWrite(LED_PCB_Pin, !ON); }
#else
       void LED_PCB_On(bool ON) { digitalWrite(LED_PCB_Pin, ON); }
#endif
       void LED_PCB_Off(void)   { return LED_PCB_On(0); }
       void LED_PCB_Flash(uint8_t Time) { LED_PCB_On(1); delay(1); LED_PCB_On(0); }
#else
static void LED_PCB_Init (void)    { }
       void LED_PCB_On   (bool ON) { }
       void LED_PCB_Off  (void)    { }
#ifdef WITH_THINKNODE_M5
       void LED_PCB_Flash(uint8_t Time) { LED_OGN_TX(Time); }
#else
       void LED_PCB_Flash(uint8_t Time) { }
#endif
#endif

// =======================================================================================================

// =======================================================================================================

static char Line[512];
static void PrintPOGNS(void);

void setup()
{
#ifdef Reset_Pin
  RESET_Init(); RESET_ON(0);                 // peripherial reset inactive
#endif

  CONS_Mutex = xSemaphoreCreateMutex();      // semaphore for sharing the writing to the console
  I2C_Mutex  = xSemaphoreCreateMutex();      // semaphore for sharing the I2C bus
  WIFI_Mutex = xSemaphoreCreateMutex();      // semaphore for sharing the WIFI usage

  NVS_Init();                                // initialize storage in flash like for parameters
#ifdef WITH_SPIFFS
  SPIFFS_Mount();                            // initialize the file system in the Flash
#endif

// #ifdef WITH_OGN
//   Radio_SlotMsg = xQueueCreate(1, sizeof(TimeSync)); // message queue for GPS to signal the new time slot
// #endif
  Random.Word+=getUniqueID(); XorShift64(Random.Word);

#ifdef Reset_Pin
  RESET_ON(1);                             // peripherial reset, not clear if to activate it here
  delay(10);
  RESET_ON(0);
  delay(10);
#endif

#ifdef Button_Pin
  Button_Init();
#endif
#if defined(Button1_Pin) && defined(WITH_EPAPER)
  RangeButton_Init();
#endif
#ifdef Button2_Pin
  OptButton_Init();
#endif
  LED_PCB_Init();
#ifdef WITH_HTIT_TRACKER
  Vext_Init();
  Vext_ON();
#endif
  Parameters.setDefault(getUniqueAddress()); // set default parameter values
  if(Parameters.ReadFromNVS()!=ESP_OK)       // try to get parameters from NVS
  { // Serial.printf("Parameters could not be read from NVS: resetting to defaults\n");
    Parameters.WriteToNVS(); }               // if did not work: try to save (default) parameters to NVS
  if(Parameters.CONbaud<2400 || Parameters.CONbaud>921600 || Parameters.CONbaud%2400)
  { Parameters.CONbaud=115200;
    Parameters.WriteToNVS(); }
  if(Parameters.BTname[0]==0)                // for the BT to work
  { Parameters.getAprsCall(Parameters.BTname);
    Parameters.WriteToNVS(); }

#ifdef HARD_NAME
  strcpy(Parameters.Hard, HARD_NAME);
#endif
#ifdef SOFT_NAME
  #ifdef WITH_OTA_HTTPS
    if (Parameters.Soft[0] == 0)             // with OTA, firmware serial number is stored as Parameters.Soft
  #endif
      strcpy(Parameters.Soft, SOFT_NAME);
#endif

#ifdef WITH_USBMSC
   USBMSC_Begin();
   USB.begin();
   USBSerial.begin(Parameters.CONbaud);
#else
  Serial.setRxBufferSize(2048);
  Serial.setTxBufferSize(4096);
  Serial.begin(Parameters.CONbaud);          // for USB Console baud rate probably does not matter here
#endif

// ovewrite Parameters with any entries from local files
Parameters.ReadFromFile("/spiffs/TRACKER.CFG");
Parameters.ReadFromFile("/spiffs/WIFI.CFG");

// last resort WIFI/OTA parameters in case configuration is lost
#ifdef WITH_WIFI
#ifdef WITH_OTA_HTTPS
  if (Parameters.WIFIname[0][0] == 0) {
    strcpy(Parameters.WIFIname[0], "OGN-OTA-WIFI");
    strcpy(Parameters.WIFIpass[0], "OpenGliderNetwork");
  }
  if (Parameters.FirmwareURL[0] == 0)
    strcpy(Parameters.FirmwareURL, "http://192.168.142.10/firmware.bin");
#endif
#endif

#if ARDUINO_USB_CDC_ON_BOOT==1
  Serial.setTxTimeoutMs(0);              // to prevent delays and blocking of threads which send data to the USB console
#endif

  GPS_UART_Init();

  Serial.printf("OGN-Tracker: Hard:%s Soft:%s\n", Parameters.Hard, Parameters.Soft);

#ifdef WITH_RTC
  rtc_slow_freq_t RTCfreq = rtc_clk_slow_freq_get();   // check if 32.768kHz XTAL is used by RTC ?
  if(RTCfreq!=RTC_SLOW_FREQ_32K_XTAL)                  // if not then attempt to configure it
  { rtc_clk_32k_enable(true);
    Serial.println("RTC: attempt to configure 32.768kHz XTAL");
    delay(1000);
    rtc_clk_slow_freq_set(RTC_SLOW_FREQ_32K_XTAL);
    RTCfreq = rtc_clk_slow_freq_get(); }
       if(RTCfreq==RTC_SLOW_FREQ_32K_XTAL) Serial.println("RTC: 32.768kHz XTAL");
  else if(RTCfreq==RTC_SLOW_FREQ_8MD256) Serial.println("RTC: 8MHz/256 XTAL");
  else if(RTCfreq==RTC_SLOW_FREQ_RTC) Serial.println("RTC: 150kHz RC");
  else Serial.println("RTC: unknown source");
#endif

#ifdef BOARD_HAS_PSRAM
  if(psramFound()) Serial.printf("PSRAM:%d/%dkB ", ESP.getFreePsram()>>10, ESP.getPsramSize()>>10);
#endif
  Serial.printf("Heap:%d/%dkB CPU:%dMHz Flash:%dMB\n",
     ESP.getFreeHeap()>>10, ESP.getHeapSize()>>10, getCpuFrequencyMhz(), ESP.getFlashChipSize()/1024/1024);

#ifdef I2C_PinSCL
  Wire.begin(I2C_PinSDA, I2C_PinSCL, (uint32_t)400000); // (SDA, SCL, Frequency) I2C on the correct pins
  Wire.setTimeOut(10);                                  // [ms]
  I2C_Scan(Wire, "I2C bus before power-controller init:");
#endif

#ifdef WITH_THINKNODE_M5
  PCA_Init();
#endif

#ifdef PMU_I2C_PinSCL
  static TwoWire PMU_I2C = TwoWire(1);
  PMU_I2C.begin(PMU_I2C_PinSDA, PMU_I2C_PinSCL, (uint32_t)400000);
  PMU_I2C.setTimeOut(10);
  // Serial.printf("Power/charge chip I2C bus initialized\n");
  I2C_Scan(PMU_I2C, "PMU I2C bus:");
#endif

#ifdef WITH_AXP
#ifdef PMU_I2C_PinSCL  // if a separate I2C bus for the PMU
  if(AXP.begin(PMU_I2C, AXP192_SLAVE_ADDRESS)!=AXP_FAIL)
#else                  // if a single I2C bus
  if(AXP.begin(Wire, AXP192_SLAVE_ADDRESS)!=AXP_FAIL)
#endif
  { HardwareStatus.AXP192=1; Serial.println("Power/charge chip AXP192 detected"); }
#ifdef PMU_I2C_PinSCL
  else if(AXP.begin(PMU_I2C, AXP202_SLAVE_ADDRESS)!=AXP_FAIL)
#else
  else if(AXP.begin(Wire, AXP202_SLAVE_ADDRESS)!=AXP_FAIL)
#endif
  { HardwareStatus.AXP202=1; Serial.println("Power/charge chip AX202 detected"); }
  else
  { Serial.println("AXP power/charge chip NOT detected"); }

  if(HardwareStatus.AXP192 || HardwareStatus.AXP202)
  { AXP.adc1Enable(AXP202_VBUS_VOL_ADC1 |
                   AXP202_VBUS_CUR_ADC1 |
                   AXP202_BATT_CUR_ADC1 |
                   AXP202_BATT_VOL_ADC1,
                   true);
#ifdef WITH_POWERON_MEMORY
    AXP.setlongPressTime(AXP_LONGPRESS_TIME_2S);
    AXP.setShutdownTime(AXP_POWER_OFF_TIME_10S);
#endif
#ifdef WITH_TBEAM10
    AXP.setPowerOutPut(AXP192_DCDC1, AXP202_ON); // 3.3V on the pin header for LCD and sensors
    AXP.setDCDC1Voltage(3300);
    AXP.setPowerOutPut(AXP192_LDO2, AXP202_ON);  // RF power
    AXP.setPowerOutPut(AXP192_LDO3, AXP202_ON);  // GPS power
    delay(150);                                  // let the LCD/sensor rail settle before TFT reset/init
#endif
#ifdef WITH_POWERON_MEMORY
    AXP.clearIRQ();
    AXP.enableIRQ(AXP202_PEK_SHORTPRESS_IRQ |
                  AXP202_PEK_LONGPRESS_IRQ  |
                  AXP202_PEK_FALLING_EDGE_IRQ |
                  AXP202_PEK_RISING_EDGE_IRQ, true);
#endif
    Serial.printf("  USB:  %5.3fV  %5.3fA\n",
              0.001f*AXP.getVbusVoltage(), 0.001f*AXP.getVbusCurrent());
    Serial.printf("  Batt: %5.3fV (%5.3f-%5.3f)A\n",
              0.001f*AXP.getBattVoltage(), 0.001f*AXP.getBattChargeCurrent(), 0.001f*AXP.getBattDischargeCurrent());
  }
#endif  // WITH_AXP
#ifdef WITH_XPOWERS
  if(PMU==0)
  {
#ifdef PMU_I2C_PinSCL
    PMU = new XPowersAXP2101(PMU_I2C);
#else
    PMU = new XPowersAXP2101(Wire);
#endif
    if(PMU->init())
    { HardwareStatus.AXP210=1; Serial.println("Power/charge chip AXP2101 detected"); }
    else
    { delete PMU; PMU=0; Serial.println("Power/charge chip AXP2101 NOT detected");
#ifdef I2C_PinSCL
      // XPowersLib may end the shared Wire bus when a probe fails. Restore it
      // before trying the AXP192 fallback or initializing the OLED/GPS.
      Wire.begin(I2C_PinSDA, I2C_PinSCL, (uint32_t)400000);
      Wire.setTimeOut(10);
#endif
    }
  }
  if(PMU==0)
  {
#ifdef PMU_I2C_PinSCL
    PMU = new XPowersAXP192(PMU_I2C);
#else
    PMU = new XPowersAXP192(Wire);
#endif
    if(PMU->init())
    { HardwareStatus.AXP192=1; Serial.println("Power/charge chip AXP192 detected"); }
    else
    { delete PMU; PMU=0; Serial.println("Power/charge chip AXP192 NOT detected");
#ifdef I2C_PinSCL
      Wire.begin(I2C_PinSDA, I2C_PinSCL, (uint32_t)400000);
      Wire.setTimeOut(10);
#endif
    }
  }
  if(HardwareStatus.AXP210)
  { PMU->enableSystemVoltageMeasure();
    PMU->enableVbusVoltageMeasure();
    PMU->enableBattVoltageMeasure();
    // It is necessary to disable the detection function of the TS pin on the board
    // without the battery temperature detection function, otherwise it will cause abnormal charging
    PMU->disableTSPinMeasure();
#ifdef WITH_TBEAM12
    // VBACKUP coin cell 3300mV
    PMU->setPowerChannelVoltage(XPOWERS_VBACKUP, 3300);
    PMU->enablePowerOutput(XPOWERS_VBACKUP);
    // RF 3300mV
    PMU->setPowerChannelVoltage(XPOWERS_ALDO2, 3300);
    PMU->enablePowerOutput(XPOWERS_ALDO2);
    // GPS 3300mV
    PMU->setPowerChannelVoltage(XPOWERS_ALDO3, 3300);
    PMU->enablePowerOutput(XPOWERS_ALDO3);
#endif
#if defined(WITH_TBEAMS3) || defined(WITH_TBEAM1W)
    // GNSS RTC PowerVDD 3300mV
    PMU->setPowerChannelVoltage(XPOWERS_VBACKUP, 3300);
    PMU->enablePowerOutput(XPOWERS_VBACKUP);
// #ifdef WITH_BME280
    PMU->setPowerChannelVoltage(XPOWERS_ALDO1, 3300);
    PMU->enablePowerOutput(XPOWERS_ALDO1);
// #endif
// #ifdef WITH_OLED
    PMU->setPowerChannelVoltage(XPOWERS_ALDO2, 3300);
    PMU->enablePowerOutput(XPOWERS_ALDO2);
// #endif
    // RF VDD 3300mV
    PMU->setPowerChannelVoltage(XPOWERS_ALDO3, 3300);
    PMU->enablePowerOutput(XPOWERS_ALDO3);
    // GNSS VDD 3300mV
    PMU->setPowerChannelVoltage(XPOWERS_ALDO4, 3300);
    PMU->enablePowerOutput(XPOWERS_ALDO4);
#ifdef WITH_SD
    // SD card VDD 3300mV
    PMU->setPowerChannelVoltage(XPOWERS_BLDO1, 3300);
    PMU->enablePowerOutput(XPOWERS_BLDO1);
#endif
#endif // WITH_TBEAMS3 || WITH_TBEAM1W
    // set charging LED flashing
    PMU->setChargingLedMode(XPOWERS_CHG_LED_BLINK_1HZ);
#ifdef WITH_POWERON_MEMORY
    PMU->setPowerKeyPressOffTime(XPOWERS_POWEROFF_10S);
    PMU->clearIrqStatus();
    PMU->enableIRQ(XPOWERS_AXP2101_PKEY_SHORT_IRQ | XPOWERS_AXP2101_PKEY_LONG_IRQ);
#endif
  }
  else if(HardwareStatus.AXP192)
  {
#ifdef WITH_POWERON_MEMORY
    PMU->setPowerKeyLongPressOnTime(XPOWERS_AXP192_LONGPRESS_2000MS);
    PMU->setPowerKeyPressOffTime(XPOWERS_POWEROFF_10S);
    PMU->clearIrqStatus();
    PMU->enableIRQ(XPOWERS_AXP192_PKEY_SHORT_IRQ | XPOWERS_AXP192_PKEY_LONG_IRQ);
#endif
  }
  if(HardwareStatus.AXP192 || HardwareStatus.AXP210)
  { Serial.printf("  USB:  %5.3fV\n", 0.001f*PMU->getVbusVoltage());
    Serial.printf("  Batt: %5.3fV %d%%\n", 0.001f*PMU->getBattVoltage(), PMU->getBatteryPercent());
    // Serial.printf("  USB:  %5.3fV  %5.3fA\n",
    //           0.001f*PMU->getVbusVoltage(), 0.001f*PMU->getVbusCurrent());
    // Serial.printf("  Batt: %5.3fV (%5.3f-%5.3f)A\n",
    //           0.001f*PMU->getBattVoltage(), 0.001f*PMU->getBattChargeCurrent(), 0.001f*PMU->getBattDischargeCurrent());
  }
#endif // WITH_XPOWERS
#ifdef BATT_ADC_CHANNEL
  if(!HardwareStatus.AXP192 && !HardwareStatus.AXP202 && !HardwareStatus.AXP210)  // if none of the power controllers detected
  { ADC_Init(); }                                               // then we use ADC to measue the battery voltage
#endif

#if defined(WITH_POWERON_MEMORY) && (defined(WITH_AXP) || defined(WITH_XPOWERS))
  if(HardwareStatus.AXP192 || HardwareStatus.AXP202 || HardwareStatus.AXP210)
    PMU_ApplyPowerOnMemory();
#endif

#if defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)
  TFT_Init();
#ifdef TFT_Rotation
  TFT.setRotation(TFT_Rotation);
#elif defined(WITH_ILI9341)
  TFT.setRotation(3);
#else
  TFT.setRotation(1);
#endif
#if defined(WITH_ILI9341) && defined(TFT_MADCTL)
  { uint8_t MadCtl = TFT_MADCTL;
    TFT.sendCommand(ILI9341_MADCTL, &MadCtl, 1); }
#endif
  // TFT.fillScreen(ST77XX_RED);
  // delay(150);
  // TFT.fillScreen(ST77XX_GREEN);
  // delay(150);
  // TFT.fillScreen(ST77XX_BLUE);
  // delay(150);
  TFT.fillScreen(ST77XX_DARKBLUE);
  TFT_BL_Init();
  TFT_BL(0);
#ifdef WITH_SLEEP
  if(!Parameters.PowerON)                  // if the tracker has been turned off by the user
  { TFT.setTextColor(ST77XX_WHITE);
    TFT.setFont(0);
    TFT.setTextSize(2);
    TFT.setCursor(32, 16);
    TFT.print("Confirm");                  // ask for confirmation to avoid acidential turn on
    TFT.setCursor(30, 48);
    TFT.print("Power-ON");
    uint8_t BLlev=0;
    int Pressed=0;
    for(int Wait=0; Wait<2000; Wait++)     // wait 2sec for confirmation
    { delay(1);
      if(BLlev<128) { BLlev++; TFT_BL(BLlev); }
      if(!Button_isPressed()) { Pressed=0; continue; }
      Pressed++;
      if(Pressed>=20) { Parameters.PowerON=1; break; } // if button pressed for 20ms
    }
    if(Parameters.PowerON)                 // if the button pressed
    { Parameters.WriteToNVS(); }
    else                                   // if not pressed: user did not confirm power-on
    { TFT_BL(0);                           // backlight to zero
      // Radio_Sleep();
      Vext_ON(0);                          // turn off external devices
#ifdef ADC_BattSenseEna
      BatterySenseEnable(0);
#endif
      esp_deep_sleep_start(); }            // enter deep sleep
  }
  // here we could detect long press at startup to reset to defaults
#endif  // WITH_SLEEP
  TFT_BL(128);
#endif  // WITH_ST7735 || WITH_ST7789 || WITH_ILI9341

#ifndef WITH_ESP32C3   //  Crash-dump has different API for ESP32-C3
  char Info[512];
  int InfoLen=0;
  esp_core_dump_init();
  esp_core_dump_summary_t *DumpSummary = (esp_core_dump_summary_t *)malloc(sizeof(esp_core_dump_summary_t));
  if(DumpSummary)
  { esp_err_t Err = esp_core_dump_get_summary(DumpSummary);
    if (Err==ESP_OK)
    { esp_core_dump_bt_info_t &BackTrace = DumpSummary->exc_bt_info;
      InfoLen=sprintf(Info, "Crash-dump: Task:%s PC:%08x [%d]\n", DumpSummary->exc_task, DumpSummary->exc_pc, BackTrace.depth);
      for(uint32_t Idx=0; Idx<BackTrace.depth && Idx<16; Idx++)
      { InfoLen+=sprintf(Info+InfoLen, " 0x%08x", BackTrace.bt[Idx]); }
    }
    free(DumpSummary); }
  if(InfoLen) Serial.println(Info);
#endif

#ifdef WITH_AP                    // with WiFi Access Point
#ifdef WITH_AP_BUTTON
    bool StartAP = Button_isPressed() && Parameters.APname[0]; // start WiFi AP when button pressed during startup and APname non-empty
#else
    bool StartAP = Parameters.APname[0]; // start WiFi AP when APname non-empty
#endif
#else  // WITH_AP
    const bool StartAP=0;
#endif // WITH_AP

#ifdef WITH_WIFI
  WIFI_State.Flags=0;
  esp_err_t Err=WIFI_Init();
#ifdef DEBUG_PRINT
  if(xSemaphoreTake(CONS_Mutex, 100))
  { Format_String(CONS_UART_Write, "WIFI_Init() => ");
    if(Err>=ESP_ERR_WIFI_BASE) Err-=ESP_ERR_WIFI_BASE;
    Format_SignDec(CONS_UART_Write, Err);
    Format_String(CONS_UART_Write, "\n");
    xSemaphoreGive(CONS_Mutex); }
#endif
#endif

#ifdef WITH_ODID_RX
  esp_err_t ODIDErr=ODID_RX_Init();
  if(ODIDErr!=ESP_OK)
    Serial.printf("ODID RX init failed: %d\n", ODIDErr);
#endif

#ifdef WITH_BT4_SPP
  if(!StartAP && Parameters.BTname[0])
  { int32_t Err=BT_SPP_Init();
    Serial.printf("Start BT4 (ESP-IDF) Serial Port: %s (%d)\n", Parameters.BTname, Err); }
#endif

#ifdef WITH_BT_SPP
  if(!StartAP && Parameters.BTname[0])
  { Serial.printf("Start BT4 (Arduino) Serial Port: %s\n", Parameters.BTname);
    BTserial.begin(Parameters.BTname); }
#endif

#ifdef WITH_BLE_SPP
  BLE_Mutex = xSemaphoreCreateMutex();
  if(!StartAP && Parameters.BTname[0])
  { Serial.printf("Start BLE (Arduino) Serial Port: %s\n", Parameters.BTname);
    BLE_SPP_Start(Parameters.BTname); }
#endif

#ifdef WITH_OLED
  OLED.begin();
#if defined(WITH_TBEAMS3) || defined(WITH_OLED_FLIP)
  OLED_Rotate=1;
#else
  OLED_Rotate=0;
#endif
  OLED.setDisplayRotation(OLED_Rotate ? U8G2_R2 : U8G2_R0);
  OLED.clearBuffer();
  OLED_DrawLogo(OLED.getU8g2(), 0);
  OLED.sendBuffer();
#endif
#if defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)
#if defined(WITH_ST7735) || defined(WITH_ST7789)
  TFT_DrawLogo();
  delay(1000);
  TFT.fillScreen(ST77XX_DARKBLUE);
#endif
  TFT_DrawID(StartAP);
#endif

#ifdef WITH_FLASHER
  Flasher_Init();
  Flasher_Play(Flasher_PattTriple);
#endif

#ifdef WITH_BEEPER
  Beep_Init();
#ifdef WITH_BEEPER_GEN
  Play_Morse('S');
#else
  Play(Play_Vol_1 | Play_Oct_0 | 0x05, 250);
  Play(Play_Vol_1 | Play_Oct_0 | 0x08, 250);
  Play(Play_Vol_0 | Play_Oct_0 | 0x00, 100);
#endif
  // Play_Morse(' ');
  // Play_Morse('O');
  // Play_Morse('G');
  // Play_Morse('N');
#endif

#ifdef WITH_SD
  SD_Init();
  if(SD_isMounted())                       // if SD card succesfully mounted at startup
  { Parameters.SaveToFlash=0;
    if(Parameters.ReadFromFile("/sdcard/TRACKER.CFG")>0)    // try to read parameters from the TRACKER.CFG file
    { if(Parameters.SaveToFlash) Parameters.WriteToNVS(); } // if succesfull and SaveToFlash==1 then save them to flash
  }
#endif

#ifdef WITH_SDLOG
  IGC_SignKey.Init();
  if(IGC_SignKey.ReadFromNVS()!=ESP_OK)
  { IGC_SignKey.Generate();
    IGC_SignKey.WriteToNVS(); }
  if(IGC_SignKey.Pub_Write((uint8_t *)Line, 512)==0)
    Format_String(CONS_UART_Write, Line);
#endif

  uint8_t Len=Format_String(Line, "$POGNS,SysStart");
  Len+=NMEA_AppendCheckCRNL(Line, Len);
  Line[Len]=0;
  if(xSemaphoreTake(CONS_Mutex, 25))
  { Format_String(CONS_UART_Write, Line);
    xSemaphoreGive(CONS_Mutex); }
  PrintPOGNS();

#ifdef WITH_SDLOG
    Log_Mutex = xSemaphoreCreateMutex();
    xTaskCreate(vTaskSDLOG, "SDLOG",   5000, NULL, 0, NULL);  // log data to SD card
#endif

#ifdef WITH_LOG
  xTaskCreate(vTaskLOG    ,  "LOG"  ,  5000, NULL, 0, NULL);  // log data to flash / SD copy needs extra stack
#endif
  xTaskCreate(vTaskGPS    ,  "GPS"  ,  5000, NULL, 1, NULL);  // read data from GPS
#if defined(WITH_BMP180) || defined(WITH_BMP280) || defined(WITH_BME280) || defined(WITH_QMC63XX) || defined(WITH_QMI8658)
  xTaskCreate(vTaskSENS   ,  "SENS" ,  5000, NULL, 1, NULL);  // read data from I2C sensors
#endif
  xTaskCreate(vTaskPROC   ,  "PROC" ,  5000, NULL, 1, NULL);  // process received packets, prepare packets for transmission
#ifdef WITH_LORAWAN
  Radio_LoRaWANInit();
#endif
  xTaskCreate(Radio_Task  ,  "RF"   ,  5000, NULL, 2, NULL);  // transmit/receive packets
#ifdef WITH_AP
  if(StartAP)
    xTaskCreate(vTaskAP,  "AP",  5000, NULL, 0, NULL);
#endif
#if defined(WITH_WIFI) && !defined(WITH_AP) && !defined(WITH_ODID_RX)
  xTaskCreate(vTaskWIFI, "WIFI", 5000, NULL, 0, NULL);
#endif
#ifdef WITH_UPLOAD
  xTaskCreate(vTaskUPLOAD, "UPLOAD",  5000, NULL, 0, NULL);
#endif
#ifdef WITH_EPAPER
  xTaskCreate(EPD_Task    ,  "EPD" ,  5000, NULL, 0, NULL);  //
#endif
#ifdef WITH_OTA_HTTPS
  xTaskCreate(vTaskOTA    , "OTA"  ,  5000, NULL, 0, NULL);
#endif

}

// =======================================================================================================

#if (configUSE_TRACE_FACILITY==1)
void PrintTasks(void (*CONS_UART_Write)(char))
{ char Line[32];

  size_t FreeHeap = xPortGetFreeHeapSize();
  Format_String(CONS_UART_Write, "Task            Pr. Stack, ");
  Format_UnsDec(CONS_UART_Write, (uint32_t)FreeHeap, 4, 3);
  Format_String(CONS_UART_Write, "kB free\n");

  UBaseType_t uxArraySize = uxTaskGetNumberOfTasks();
  TaskStatus_t *pxTaskStatusArray = (TaskStatus_t *)pvPortMalloc( uxArraySize * sizeof( TaskStatus_t ) );
  if(pxTaskStatusArray==0) return;
  uxArraySize = uxTaskGetSystemState( pxTaskStatusArray, uxArraySize, NULL );
  for(UBaseType_t T=0; T<uxArraySize; T++)
  { TaskStatus_t *Task = pxTaskStatusArray+T;
    uint8_t Len=Format_String(Line, Task->pcTaskName, configMAX_TASK_NAME_LEN, 0);
    // for( ; Len<=configMAX_TASK_NAME_LEN; )
    //   Line[Len++]=' ';
    Len+=Format_UnsDec(Line+Len, (uint32_t)(Task->uxCurrentPriority), 2); Line[Len++]=' ';
    // Line[Len++]='0'+Task->uxCurrentPriority; Line[Len++]=' ';
    Len+=Format_UnsDec(Line+Len, (uint32_t)(Task->usStackHighWaterMark), 3);
    Line[Len++]='\n'; Line[Len]=0;
    Format_String(CONS_UART_Write, Line);
  }
  vPortFree( pxTaskStatusArray );
}
#endif

static NMEA_RxMsg NMEA;
#ifdef WITH_GPS_UBX_PASS
static UBX_RxMsg  UBX;
#endif

static void PrintParameters(void)                              // print parameters stored in Flash
{ Parameters.Print(Line);
  if(!xSemaphoreTake(CONS_Mutex, 100)) return;                 // ask exclusivity on UART1
  Format_String(CONS_UART_Write, Line);
  xSemaphoreGive(CONS_Mutex); }                                // give back UART1 to other tasks

static void WritePOGNS(void (*Write)(char))
{ Parameters.WritePOGNS(Line);
  Format_String(Write, Line);
  Parameters.WritePOGNS_Pilot(Line);
  Format_String(Write, Line);
  Parameters.WritePOGNS_Acft(Line);
  Format_String(Write, Line);
  Parameters.WritePOGNS_Comp(Line);
  Format_String(Write, Line);
#ifdef WITH_AP
  Parameters.WritePOGNS_AP(Line);
  Format_String(Write, Line);
#endif
#ifdef WITH_STRATUX
  Parameters.WritePOGNS_Stratux(Line);
  Format_String(Write, Line);
#endif
}

static void PrintPOGNS(void)                                   // print parameters in the $POGNS form
{ if(!xSemaphoreTake(CONS_Mutex, 100)) return;
  WritePOGNS(CONS_UART_Write);
  xSemaphoreGive(CONS_Mutex); }

#ifdef WITH_BLE_SPP
static NMEA_RxMsg BLE_NMEA;

static void BLE_PrintPOGNS(void)
{ if(!xSemaphoreTake(BLE_Mutex, 100)) return;
  WritePOGNS(BLE_UART_Write);
  xSemaphoreGive(BLE_Mutex); }

static int ProcessBLEinput(void)
{ int Count=0;
  for( ; ; )
  { char Byte;
    int Err=BLE_SPP_RxFIFO.Read(Byte);
    if(Err<=0) break;
    Count++;
    BLE_NMEA.ProcessByte(Byte);
    if(!BLE_NMEA.isComplete()) continue;
#ifdef WITH_CONFIG
    if(BLE_NMEA.isPOGNS() && ((!BLE_NMEA.hasCheck()) || BLE_NMEA.isChecked()))
    { if(BLE_NMEA.Parms==0) BLE_PrintPOGNS();
      else
      { Parameters.ReadPOGNS(BLE_NMEA);
        Parameters.WriteToNVS(); }
    }
#endif
    BLE_NMEA.Clear();
  }
  return Count; }
#endif

#ifdef WITH_CONFIG
static void ReadParameters(void)  // read parameters requested by the user in the NMEA sent.
{ if((!NMEA.hasCheck()) || NMEA.isChecked() )
  { PrintParameters();
    if(NMEA.Parms==0) { PrintPOGNS(); return; }                              // if no parameter given
    Parameters.ReadPOGNS(NMEA);
    PrintParameters();
    esp_err_t Err = Parameters.WriteToNVS();                                                  // erase and write the parameters into the Flash
  }
}
#endif

#ifdef WITH_LOOKOUT
static void ListTraffic(void)
{ char Line[160];
  for( uint8_t Idx=0; Idx<Look.MaxTargets; Idx++)
  { const LookOut_Target *Tgt = Look.Target+Idx; if(!Tgt->Alloc) continue;
    int Len=Tgt->Print(Line);
    Line[Len++]=' ';
    Len+=Tgt->Pos.Print(Line+Len);
    Serial.printf("%2d: %s\n", Idx, Line); }
}
#endif

#ifdef WITH_LOG
static void ListLogFile(void)
{ if(NMEA.Parms!=1) return;
#ifdef DEBUG_PRINT
  xSemaphoreTake(CONS_Mutex, 25);
  Format_String(CONS_UART_Write, "ListLogFile() ");
  Format_String(CONS_UART_Write, (const char *)NMEA.ParmPtr(0), 0, 12);
  Format_String(CONS_UART_Write, " ");
  Format_UnsDec(CONS_UART_Write, (uint32_t)NMEA.ParmLen(0));
  Format_String(CONS_UART_Write, "\n");
  xSemaphoreGive(CONS_Mutex);
#endif
  uint32_t FileTime = FlashLog_ReadShortFileTime((const char *)NMEA.ParmPtr(0), NMEA.ParmLen(0));
  if(FileTime==0) return;
#ifdef DEBUG_PRINT
  xSemaphoreTake(CONS_Mutex, 25);
  Format_String(CONS_UART_Write, "ListLogFile() ");
  Format_Hex(CONS_UART_Write, FileTime);
  Format_String(CONS_UART_Write, "\n");
  xSemaphoreGive(CONS_Mutex);
#endif
  FlashLog_ListFile(FileTime);
}
#endif

#ifdef WITH_CONFIG
static void ReadPFLAC(void)  // read parameters requested by the user in the NMEA
{ if((!NMEA.hasCheck()) || NMEA.isChecked() )
  { PrintParameters();
    // if(NMEA.Parms==0) { PrintPOGNS(); return; }                              // if no parameter given
    Parameters.ReadPFLAC(NMEA);
    PrintParameters();
    esp_err_t Err = Parameters.WriteToNVS();                                                  // erase and write the parameters into >
  }
}
#endif

static void ReadPFLA(void)  // read and interprete $PFLAx NMEA
{ if(NMEA.isPFLAC()) return ReadPFLAC();

}

static void ProcessNMEA(void)     // process a valid NMEA that we got to the console
{
#ifdef WITH_CONFIG
  if(NMEA.isPOGNS()) ReadParameters();
  if(NMEA.isPFLA()) ReadPFLA();
#endif
#ifdef WITH_LOG
  if(NMEA.isPOGNL()) ListLogFile();
#endif
}

#ifdef WITH_LORAWAN
static void PrintLoRaWAN()
{ if(!xSemaphoreTake(CONS_Mutex, 100)) return;
  bool Joined = (WANdev.State>>1)&1;
  const char *State = Joined?"Conn.":"not-Conn.";
  if(!WANdev.Enable) State = "Disabled";
  Serial.printf("LoRaWAN: %s", State);
  if(Joined) Serial.printf(" %08X:%08X", WANdev.HomeNetID, WANdev.DevAddr);
  Serial.printf(" Nonce:%08X Up:%u Dn:%d Tx:%u Rx:%u %ddBm %+4.1fdB",
           WANdev.DevNonce, WANdev.UpCount, WANdev.DnCount, WANdev.TxCount, WANdev.RxCount,
           WANdev.RxRSSI, 0.25*WANdev.RxSNR);
  Serial.printf("\n");
  xSemaphoreGive(CONS_Mutex); }
#endif

static void ProcessCtrlF(void)                                  // list log files to the console
{
#ifdef WITH_SPIFFS
  if(!SPIFFS_Mounted) return;
#endif
  if(!xSemaphoreTake(CONS_Mutex, 50)) return;
#ifdef WITH_SPIFFS
  char FullName[32];
  strcpy(FullName, "/spiffs/");
  struct stat Stat;
  uint32_t Files=0;                                          // count/list files in SPIFFS
  DIR *Dir=opendir(FullName);                                // open SPIFFS top directory
  if(Dir)
  { for( ; ; )                                               // loop over files
    { struct dirent *Ent = readdir(Dir); if(!Ent) break;     // get the next file of the directory
      if(Ent->d_type != DT_REG) continue;                    // if not a regular file (directory, link, ...): then skip
      char *Name = Ent->d_name;
      strcpy(FullName+8, Name);
      if(stat(FullName, &Stat)<0) continue;
      Format_String(CONS_UART_Write, FullName);
      CONS_UART_Write(' ');
      Format_UnsDec(CONS_UART_Write, (uint32_t)Stat.st_size);
      // if(Stat.st_size==0) { unlink(FullName); }           // remove files with zero length
      Format_String(CONS_UART_Write, "\n");
      Files++; }                                             // count the (regular) files
    closedir(Dir); }
  Format_String(CONS_UART_Write, "SPIFFS: ");
  size_t Total, Used;
  if(SPIFFS_Info(Total, Used)==0)                            // get the SPIFFS usage summary
  { Format_UnsDec(CONS_UART_Write, (uint32_t)(Used/1024));
    Format_String(CONS_UART_Write, "kB used, ");
    Format_UnsDec(CONS_UART_Write, (uint32_t)(Total/1024));
    Format_String(CONS_UART_Write, "kB total, "); }
  Format_UnsDec(CONS_UART_Write, Files);
  Format_String(CONS_UART_Write, " files\n");
#endif
  xSemaphoreGive(CONS_Mutex); }

static void ProcessCtrlC(void)                                  // print system state to the console
{ if(!xSemaphoreTake(CONS_Mutex, 50)) return;
  Parameters.Print(Line);
  Format_String(CONS_UART_Write, Line);
  Format_String(CONS_UART_Write, "GPS: ");
  Format_UnsDec(CONS_UART_Write, GPS_getBaudRate(), 1);
  Format_String(CONS_UART_Write, "bps");
  CONS_UART_Write(',');
  Format_UnsDec(CONS_UART_Write, GPS_PosPeriod, 4, 3);
  CONS_UART_Write('s');
  if(GPS_Status.PPS)         Format_String(CONS_UART_Write, ",PPS");
  if(GPS_Status.NMEA)        Format_String(CONS_UART_Write, ",NMEA");
  if(GPS_Status.UBX)         Format_String(CONS_UART_Write, ",UBX");
  if(GPS_Status.MAV)         Format_String(CONS_UART_Write, ",MAV");
  if(GPS_Status.BaudConfig)  Format_String(CONS_UART_Write, ",BaudOK");
  if(GPS_Status.ModeConfig)  Format_String(CONS_UART_Write, ",ModeOK");
  CONS_UART_Write('\r'); CONS_UART_Write('\n');
  // PrintTasks(CONS_UART_Write);                               // print the FreeRTOS tasks

  Parameters.Write(CONS_UART_Write);                         // write the parameters to the console

  Format_String(CONS_UART_Write, "Batt:");
  Format_UnsDec(CONS_UART_Write, (10*BatteryVoltage+128)>>8, 5, 4);
  Format_String(CONS_UART_Write, "V ");
  Format_SignDec(CONS_UART_Write, (600*BatteryVoltageRate+128)>>8, 3, 1);
  Format_String(CONS_UART_Write, "mV/min\n");

  xSemaphoreGive(CONS_Mutex); }

static void ProcessCtrlX(void)
{ static uint32_t LastTime=0;
  uint32_t Time=millis();
  uint32_t Diff=Time-LastTime;
  if(Diff<1000)
  { // SysLog_Line("Restart from console", 1, 50);
    // ShutDownReq=1;
#ifdef WITH_SPIFFS
    FlashLog_SaveReq=1;
#endif
    vTaskDelay(2000);
    ESP.restart(); }
  LastTime=Time; }

#ifdef WITH_WIFI
static void PrintWiFi(void)
{
  if(!xSemaphoreTake(CONS_Mutex, 100)) return;

  wifi_mode_t Mode=WIFI_MODE_NULL;
  esp_err_t Err=esp_wifi_get_mode(&Mode);
  Format_String(CONS_UART_Write, "WiFi: ");
  if(Err!=ESP_OK)
  { Format_String(CONS_UART_Write, "unknown, status: not initialized\n");
    xSemaphoreGive(CONS_Mutex);
    return; }

  if(Mode==WIFI_MODE_NULL)       Format_String(CONS_UART_Write, "OFF");
  else if(Mode==WIFI_MODE_STA)   Format_String(CONS_UART_Write, "STA");
  else if(Mode==WIFI_MODE_AP)    Format_String(CONS_UART_Write, "AP");
  else if(Mode==WIFI_MODE_APSTA) Format_String(CONS_UART_Write, "AP+STA");
  else                           Format_String(CONS_UART_Write, "unknown");

  tcpip_adapter_ip_info_t IPInfo={0, 0, 0};
  bool HasIP=false;
  if(Mode==WIFI_MODE_STA || Mode==WIFI_MODE_APSTA)
  { if(tcpip_adapter_get_ip_info(TCPIP_ADAPTER_IF_STA, &IPInfo)==ESP_OK)
      HasIP=IPInfo.ip.addr!=0; }
  else if(Mode==WIFI_MODE_AP)
  { if(tcpip_adapter_get_ip_info(TCPIP_ADAPTER_IF_AP, &IPInfo)==ESP_OK)
      HasIP=IPInfo.ip.addr!=0; }

  int RSSI=0;
  bool HasRSSI=false;
  if((Mode==WIFI_MODE_STA || Mode==WIFI_MODE_APSTA) &&
     (HasIP || WIFI_State.isConnected==3))
    HasRSSI=esp_wifi_sta_get_rssi(&RSSI)==ESP_OK;

  // Format_String(CONS_UART_Write, ", status: ");
  Format_String(CONS_UART_Write, ", ");
  if(Mode==WIFI_MODE_NULL)
    Format_String(CONS_UART_Write, "off");
  else if(Mode==WIFI_MODE_AP)
    Format_String(CONS_UART_Write, "active");
  else if(HasIP || WIFI_State.hasIP==3)
    Format_String(CONS_UART_Write, "connected");
  else if(WIFI_State.isConnected==3)
    Format_String(CONS_UART_Write, "associated");
  else
    Format_String(CONS_UART_Write, "not connected");
  if(IPInfo.ip.addr!=0)
  { // Format_String(CONS_UART_Write, ", IP: ");
    Format_String(CONS_UART_Write, ", ");
    IP_Print(CONS_UART_Write, IPInfo.ip.addr); }
  if(HasRSSI)
  { // Format_String(CONS_UART_Write, ", RSSI: ");
    Format_String(CONS_UART_Write, ", ");
    Format_SignDec(CONS_UART_Write, RSSI);
    Format_String(CONS_UART_Write, " dBm"); }
  Format_String(CONS_UART_Write, "\n");
  xSemaphoreGive(CONS_Mutex); }
#endif // WITH_WIFI

#ifdef WITH_ODID_RX
void PrintRID(void)
{ ODID_RX_Counters Counts;
  ODID_RX_GetCounters(&Counts);
  if(!xSemaphoreTake(CONS_Mutex, 100)) return;
  Serial.printf("All:%lu BCN:%lu NAN:%lu FID:%lu\n", Counts.All, Counts.Beacon, Counts.Nan, Counts.FrenchID);
  xSemaphoreGive(CONS_Mutex); }
#endif

static int ProcessInput(void)
{
  const uint8_t CtrlB = 'B'-'@';
  const uint8_t CtrlC = 'C'-'@';
  const uint8_t CtrlF = 'F'-'@';
  const uint8_t CtrlI = 'I'-'@';
  const uint8_t CtrlL = 'L'-'@';
  const uint8_t CtrlO = 'O'-'@';
  const uint8_t CtrlP = 'P'-'@';
  const uint8_t CtrlT = 'T'-'@';
  const uint8_t CtrlW = 'W'-'@';
  const uint8_t CtrlX = 'X'-'@';

  int Count=0;
  for( ; ; )
  { uint8_t Byte; int Err=CONS_UART_Read(Byte); if(Err<=0) break; // get byte from console, if none: exit the loop
    Count++;
#ifndef WITH_GPS_UBX_PASS                                          // when transparency to the GPS not requested
    if(Byte==CtrlC) ProcessCtrlC();                                // if Ctrl-C: print parameters
    if(Byte==CtrlF) ProcessCtrlF();                                // if Ctrl-F: list files
#ifdef WITH_SPIFFS
    if(Byte==CtrlL) FlashLog_ListFiles();                          // if Ctrl-L: list log files
#endif
#ifdef WITH_LORAWAN
    if(Byte==CtrlO) PrintLoRaWAN();                                // if Ctrl-O: print LoRaWAN status
#endif
#ifdef WITH_LOOKOUT
    if(Byte==CtrlT) ListTraffic();                                 // if Ctrl-T: print traffic
#endif
#ifdef WITH_ODID_RX
    if(Byte==CtrlI) PrintRID();                                 // if Ctrl-T: print traffic
#endif
    if(Byte==CtrlX) ProcessCtrlX();                                // double Ctrl-X restarts the system
#endif // of WITH_GPS_UBX_PASS
#ifdef WITH_WIFI
    if(Byte==CtrlW) PrintWiFi();
#endif
#ifdef WITH_OTA_HTTPS
    if(Byte==CtrlP) print_ota_status();                            // print OTA partitions
#endif

    NMEA.ProcessByte(Byte);                                       // pass the byte through the NMEA processor
    if(NMEA.isComplete())                                         // if complete NMEA:
    {
#ifdef WITH_GPS_NMEA_PASS
      if(NMEA.isChecked())
      { if(NMEA.isP()) NMEA.Send(GPS_UART_Write); }
#endif
      ProcessNMEA();                                              // interpret the NMEA
      NMEA.Clear(); }                                             // clear the NMEA processor for the next sentence
#ifdef WITH_GPS_UBX_PASS
    UBX.ProcessByte(Byte);
    if(UBX.isComplete())
    { UBX.Send(GPS_UART_Write);                                   // is there a need for a Mutex on the GPS UART ?
      UBX.Clear(); }
#endif
  }
  return Count; }

// static uint32_t PrevMillis=0;

void loop()
{ // uint32_t Now=millis();
  // uint32_t Diff=Now-PrevMillis;
  // if(Diff==0) { vTaskDelay(1); Diff++; }
  // if(Diff>10) Diff=10;
  vTaskDelay(1);
#ifdef WITH_BEEPER
  Play_TimerCheck(1);              // handle playing notes on the buzzer
#endif
#ifdef WITH_FLASHER
  Flasher_TimerCheck(1);           // handle playing pulses on the flasher LEDs
#endif
  OGN_LED_Flash();                 // flash LEDs as requested by Radio Tx/Rx
#ifdef Button_Pin
  Button.loop();                   // handle button presses
#endif
#if defined(Button1_Pin) && defined(WITH_EPAPER)
  RangeButton.loop();              // handle traffic range button
#endif
#ifdef Button2_Pin
  OptButton.loop();                // handle button presses
#endif
#ifdef WITH_POWERON_MEMORY
  bool PMU_ShortPress=false, PMU_LongPress=false;
  PMU_ButtonPress(PMU_ShortPress, PMU_LongPress);
  if(PMU_LongPress)
    PrimaryButton_Long();
  else
  if(PMU_ShortPress)
    PrimaryButton_Single();
#endif
#if defined(WITH_SD) && defined(WITH_LOOKOUT)
  DDB_Loop();
#endif
#ifdef WITH_BLE_SPP
  BLE_SPP_Check();                 // handle Bluetooth
#endif
  while(ProcessInput()>0);         // handle console input
#ifdef WITH_BLE_SPP
  while(ProcessBLEinput()>0);      // handle application input over BLE
#endif
  static GPS_Position *PrevGPS=0;
  GPS_Position *GPS = GPS_getPosition();
  if(GPS==0) { GPS = GPS_Pos+GPS_PosIdx; }
  // if(GPS && !GPS->isTimeValid()) GPS==0;
#if defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)
  uint32_t IDScrollNow=millis();
  if(TFT_Page==1 && !TFT_PageOFF
#if defined(WITH_ESP32) && defined(Button_Pin)
     && !TFT_AcftTypeSelect
#endif
    )
  { if(IDScrollNow-TFT_IDScrollTick>=TFT_IDScrollPeriod)
    { TFT_IDScrollTick=IDScrollNow;
      TFT_IDScrollNext();
      TFT_PageChange=1; } }
  else TFT_IDScrollTick=IDScrollNow;
#if defined(WITH_LORAWAN) && defined(WITH_HTIT_TRACKER) && defined(WITH_ST7735)
  if(TFT_TTNView==2)
  { uint8_t Status=Radio_LoRaWANRegisterStatus();
    if(Status!=TFT_TTNLastRegisterStatus)
    { TFT_TTNLastRegisterStatus=Status;
      TFT_PageChange=1; } }
#endif
#ifdef WITH_ODID_RX
  static uint32_t ODIDCountDrawTick=0;
  const uint32_t ODIDCountDrawNow=millis();
  if(TFT_Page==10 && !TFT_PageOFF)
  { if(ODIDCountDrawNow-ODIDCountDrawTick>=1000)
    { ODIDCountDrawTick=ODIDCountDrawNow;
      TFT_PageChange=1; } }
  else ODIDCountDrawTick=ODIDCountDrawNow;
#endif
  if(TFT_PageChange)
  { TFT_PageChange=0;
    if(TFT_DrawPage(GPS)==0) TFT_NextPage(); }
#endif
#ifdef WITH_OLED
#ifdef WITH_QMC63XX
  if(OLED_Page==OLED_Page_Compass && Magn_Calibrate)
  { static uint32_t OLED_CompassCalibTime=0;
    uint32_t Now=millis();
    if(Now-OLED_CompassCalibTime>=250)
    { OLED_CompassCalibTime=Now;
      OLED_PageChange=1; } }
#endif
  if(OLED_PageChange)
  { OLED_PageChange=0;
    if(OLED_DrawPage(GPS)==0) OLED_NextPage(); }
#endif
  if(GPS!=PrevGPS)
  {
/*
#ifdef WITH_OLED
    OLED.clearBuffer();
    if(GPS->isDateValid())
    { OLED_DrawGPS(OLED.getU8g2(), GPS);
      OLED_DrawStatusBar(OLED.getU8g2(), GPS); }
    else
      OLED_DrawLogo(OLED.getU8g2());
    if(xSemaphoreTake(I2C_Mutex, 100))
    { // uint32_t Time=millis();
      OLED.sendBuffer();                // takes about 40 ms
      // Time=millis()-Time; Serial.printf("OLED.sendBuffer():%ums\n", Time);
      xSemaphoreGive(I2C_Mutex); }
#endif
*/
#ifdef WITH_OLED
    OLED_PageChange=1;
#ifdef WITH_OLED_DIM
    uint32_t msTime = millis();
    if(BatteryVoltageRate>0x10) OLED_PageActive = msTime;
    uint32_t Age = msTime-OLED_PageActive;
    OLED_PageOFF = Age>OLED_PageTimeout;
#else
    OLED_PageOFF = 0;
#endif
    if(OLED_PageOFF) OLED.setPowerSave(1);
               else  OLED.setPowerSave(0);
#endif
#if defined(WITH_ST7735) || defined(WITH_ST7789) || defined(WITH_ILI9341)
    TFT_PageChange=1;
#ifdef WITH_TFT_DIM
    uint32_t msTime = millis();
    if(BatteryVoltageRate>0x10) TFT_PageActive = msTime;
    uint32_t Age = msTime-TFT_PageActive;
    TFT_PageOFF = Age>TFT_PageTimeout;
#else
    TFT_PageOFF = 0;
#endif
    TFT_SetPowerSave(TFT_PageOFF);
#endif // WITH_ST7735 || WITH_ST7789 || WITH_ILI9341
    PrevGPS=GPS; }
}

// =======================================================================================================
