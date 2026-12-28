#include <Arduino.h>

#ifdef WITH_OGN

// #define WITH_LORAWAN_DEBUG  /// to debug the TTN code

#include <RadioLib.h>
#include "ogn-radio.h"

#include "manchester.h"
#include "adsl-hop.h"
#include "gps.h"
#include "proc.h"

#include "timesync.h"

#ifdef WITH_SDLOG
#include "sdlog.h"
#endif

// #define DEBUG_RX    // print debug info for received packets
// #define DEBUG_SLOT  // print debug info when the TX/RX slot starts

static char Line[640];

// =======================================================================================================

 FreqPlan Radio_FreqPlan;       // RF frequency hopping scheme

 // quques for transmitted packets
 FIFO<OGN_TxPacket<OGN_Packet>, 4> OGN_TxFIFO;              // OGN packets to be transmitted
 FIFO<ADSL_Packet,              4> ADSL_TxFIFO;             // ADS-L packets to be transmitted
 // FIFO<ADSL_RID,                 4> RID_TxFIFO;
#ifdef WITH_PAW
 FIFO<PAW_Packet,               4> PAW_TxFIFO;              // PilotAware packets to be transmitted
#endif

#ifdef WITH_FANET
 FIFO<FANET_Packet,             4> FNT_TxFIFO;              // FANET packets to be transmitted
 FIFO<FANET_RxPacket,           4> FNT_RxFIFO;              // received FANET packets
#endif

#ifdef WITH_MESHT
 FIFO<MESHT_Packet,             4> MSH_TxFIFO;
#endif

 // queue for received packets
 FIFO<FSK_RxPacket,             8> FSK_RxFIFO;              // received packets of OGN, ADS-L, LDR

 QueueHandle_t Radio_SlotMsg;   // to tell the Radio_Task about the new time-slot

// FLARMv6 SYNC: 0xF531FAB6 encoded in Manchester
// static const uint8_t FLR6_SYNC[8] = { 0x55, 0x99, 0xA5, 0xA9, 0x55, 0x66, 0x65, 0x96 };
// OGNv1 SYNC:       0x0AF3656C encoded in Manchester
// static const uint8_t OGN1_SYNC[8] = { 0xAA, 0x66, 0x55, 0xA5, 0x96, 0x99, 0x96, 0x5A };
// static const uint8_t *OGN_SYNC = OGN1_SYNC;
// ADS-L SYNC:       0xF5724B18 encoded in Manchester (fixed packet length 0x18 is included)
// static const uint8_t ADSL_SYNC[8] = { 0x55, 0x99, 0x95, 0xA6, 0x9A, 0x65, 0xA9, 0x6A };
// RID SYNC:         0xF5724B24 encoded in Manchester (fixed packet length 0x24 is included)
// static const uint8_t RID_SYNC[8]  = { 0x55, 0x99, 0x95, 0xA6, 0x9A, 0x65, 0xA6, 0x9A };
// O-Band SYNC
// static const uint8_t OBAND_SYNC[10] = { 0xF5, 0x72, 0x4B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } ;
// static const uint8_t OBAND_SYNC[4] = { 0xB4, 0x2B, 0x00, 0x00 } ;

// PilotAware SYNC, includes net-address which is always zero, and the packet size which is always 0x18 = 24
static const uint8_t SYNC_LDR [10] = { 0xB4, 0x2B, 0x00, 0x00, 0x00, 0x00, 0x18, 0x71, 0x00, 0x00 };

// =======================================================================================================

uint32_t Radio_msLiveTime = 0;
uint32_t Radio_msDeadTime = 0;
static volatile bool Radio_PowerDownReady=false;

bool Radio_IsPowerDownReady(void)
{ return Radio_PowerDownReady; }

uint32_t Radio_TxCount[8] = { 0, 0, 0, 0, 0, 0, 0, 0 } ; // transmitted packet counters
uint32_t Radio_RxCount[12] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 } ; // received packet counters

int32_t Radio_TxCredit = 60000;                        // [ms]
float   Radio_PktRate = 0.0f;                          // [Hz] received packet rate
const float Radio_PktUpdate = 0.05f;                   // weight to update the packet rate
float   Radio_BkgRSSI = -105.0f;                       // [dBm] background noise seen by the receiver
const float Radio_BkgUpdate = 0.05f;                   // weight to update the background noise

#ifdef TX_PA_GAIN
const int16_t Radio_TxPwrGain = TX_PA_GAIN;
#else
const int16_t Radio_TxPwrGain = 0;                     // [dBm] gain of a PA or loss of the filter/cable
#endif

// =======================================================================================================

#ifdef WITH_SX1276
static SX1276 Radio = new Module(Radio_PinCS, Radio_PinIRQ, Radio_PinRST, -1);                // create SX1276 RF module
static bool Radio_IRQ(void) { return digitalRead(Radio_PinIRQ); }
 const char *Radio_ChipType = "SX1276";
#endif
#ifdef WITH_SX1262
static SX1262 Radio = new Module(Radio_PinCS, Radio_PinIRQ1, Radio_PinRST, Radio_PinBusy);    // create sx1262 RF module
static bool Radio_IRQ(void) { return digitalRead(Radio_PinIRQ1); }
 const char *Radio_ChipType = "SX1262";
#endif

 uint8_t Radio_ChipVersion     = 0x00;
 int8_t  Radio_ChipTemperature = -128;

// =======================================================================================================
// this switch in present in Wio-Tracker, not sure about other devices

#ifdef Radio_PinRXEN
static void Radio_RXEN(bool ON=1) { digitalWrite(Radio_PinRXEN, ON); }
#else
static void Radio_RXEN(bool ON=1) { }
#endif

#ifdef WITH_SX1262
#ifndef Radio_TCXO_Voltage
#define Radio_TCXO_Voltage 1.6
#endif

#if RADIOLIB_VERSION_MAJOR >= 8
static RadioLibTCXOVoltage_t Radio_TCXOVoltageEnum(void)
{
  RadioLibTCXOVoltage_t Voltage=VoltageNone;
  switch((int)(Radio_TCXO_Voltage*10+0.5f))
  { case 0:  Voltage=VoltageNone; break;
    case 16: Voltage=Voltage1V6; break;
    case 17: Voltage=Voltage1V7; break;
    case 18: Voltage=Voltage1V8; break;
    case 22: Voltage=Voltage2V2; break;
    case 24: Voltage=Voltage2V4; break;
    case 27: Voltage=Voltage2V7; break;
    case 30: Voltage=Voltage3V0; break;
    case 33: Voltage=Voltage3V3; break;
    default: Voltage=VoltageNone; break;
  }
  return Voltage;
}
#endif

#if RADIOLIB_VERSION_MAJOR < 8
static int Radio_SetTCXO(void)
{
  return Radio.setTCXO(Radio_TCXO_Voltage);
}
#endif

static int Radio_SetRxBoostedGainMode(void)
{ int State=Radio.setRxBoostedGainMode(true);                          // 2mA more current but boosts sensitivity
  if(State) return State;
  // Semtech/Heltec/Meshtastic RX sensitivity patch for SX1262: set bit 0 of register 0x08B5.
  Radio.mod->SPIsetRegValue(0x08B5, 0x01, 0, 0);
  return 0; }
#endif

// =======================================================================================================

#ifdef WITH_SX1262
#define WITH_RADIO_CACHE
#endif

// #define WITH_SX1276_AFC

#ifdef WITH_RADIO_CACHE
static uint32_t Radio_Cache_Freq = 0;
static int16_t Radio_Cache_TxPower = INT16_MIN;
static uint32_t Radio_Cache_BitRate = 0;
static uint32_t Radio_Cache_FreqDev = 0;
static uint32_t Radio_Cache_RxBandwidth = 0;
static uint16_t Radio_Cache_PreambleLength = 0xFFFF;
static uint8_t Radio_Cache_DataShaping = 0xFF;
static uint8_t Radio_Cache_SyncLen = 0xFF;
static uint8_t Radio_Cache_SyncWord[8];
static uint8_t Radio_Cache_Encoding = 0xFF;
static uint8_t Radio_Cache_CRCMode = 0xFF;
static uint8_t Radio_Cache_CRCLen = 0xFF;
static bool Radio_Cache_CRCEnable = false;
static bool Radio_Cache_CRCType = false;
static uint16_t Radio_Cache_CRCInitial = 0;
static uint16_t Radio_Cache_CRCPolynomial = 0;
static bool Radio_Cache_CRCInverted = false;
static uint8_t Radio_Cache_PacketMode = 0xFF;
static uint8_t Radio_Cache_PacketLen = 0xFF;
#endif

static void Radio_Cache_Clear(void)
{
#ifdef WITH_RADIO_CACHE
  Radio_Cache_Freq = 0;
  Radio_Cache_TxPower = INT16_MIN;
  Radio_Cache_BitRate = 0;
  Radio_Cache_FreqDev = 0;
  Radio_Cache_RxBandwidth = 0;
  Radio_Cache_PreambleLength = 0xFFFF;
  Radio_Cache_DataShaping = 0xFF;
  Radio_Cache_SyncLen = 0xFF;
  Radio_Cache_Encoding = 0xFF;
  Radio_Cache_CRCMode = 0xFF;
  Radio_Cache_PacketMode = 0xFF;
  Radio_Cache_PacketLen = 0xFF;
#endif
}

#if defined(WITH_SX1276) && defined(WITH_SX1276_AFC)
static int Radio_setupAFC(uint32_t Bandwidth)
{ int ErrState=0; int State=0;
  State=Radio.setAFC(false);
  if(State) ErrState=State;
  State=Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_AFC_FEI, RADIOLIB_SX127X_AFC_CLEAR, 1, 1);
  if(State) ErrState=State;
  State=Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_AFC_FEI, 0, 1, 1);
  if(State) ErrState=State;
  // Every packet may have a different transmitter offset, so clear the AFC correction at each AFC start.
  State=Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_AFC_FEI, RADIOLIB_SX127X_AFC_AUTO_CLEAR_ON, 0, 0);
  if(State) ErrState=State;
#if RADIOLIB_VERSION_MAJOR >= 8
  State=Radio.setAFCBandwidth(Bandwidth);                           // [Hz] auto-frequency-tune bandwidth
#else
  State=Radio.setAFCBandwidth(0.001f*Bandwidth);                     // [kHz] auto-frequency-tune bandwidth
#endif
  if(State) ErrState=State;
  State=Radio.setAFCAGCTrigger(RADIOLIB_SX127X_RX_TRIGGER_PREAMBLE_DETECT);
  if(State) ErrState=State;
  State=Radio.setAFC(true);                                          // run AFC at each receiver startup
  if(State) ErrState=State;
  return ErrState; }
#endif

static int Radio_setFrequency(uint32_t Freq)              // [Hz] set receive/transmit frequency
{ Freq += (int64_t)Parameters.RFchipFreqCorr*Freq/10000000; // apply frequency correction
#ifdef WITH_RADIO_CACHE
  if(Freq==Radio_Cache_Freq) return 0;
#endif
  uint32_t msDead = millis();
#if RADIOLIB_VERSION_MAJOR >= 8
  int State=Radio.setFrequency(Freq);
#else
  int State=Radio.setFrequency(1e-6f*Freq);
#endif
  msDead = millis()-msDead; Radio_msDeadTime+=msDead;
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_Freq = Freq;
#endif
  return 0; }

static int Radio_setOutputPower(int16_t TxPower)        // [dBm] set transmitter power
{ TxPower-=Radio_TxPwrGain;
  if(TxPower<0) TxPower=0;
#ifdef WITH_SX1276
  else if(TxPower>20) TxPower=20;
#endif
#ifdef WITH_SX1262
  else if(TxPower>22) TxPower=22;
#endif
#ifdef WITH_RADIO_CACHE
  if(TxPower==Radio_Cache_TxPower) return 0;
#endif
  uint32_t msDead = millis();
  int State=Radio.setOutputPower((int8_t)TxPower);
  msDead = millis()-msDead; Radio_msDeadTime+=msDead;
  if(State) return State;
  msDead = millis();
  State=Radio.setCurrentLimit(140);                // values are 0 to 140 mA for SX1262, default is 60
  msDead = millis()-msDead; Radio_msDeadTime+=msDead;
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_TxPower=TxPower;
#endif
  return 0; }

static int Radio_setDataShaping(uint8_t Shaping)
{
#ifdef WITH_RADIO_CACHE
  if(Shaping==Radio_Cache_DataShaping) return 0;
#endif
  int State=Radio.setDataShaping(Shaping);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_DataShaping = Shaping;
#endif
  return 0; }

static int Radio_setBitRate(uint32_t BitRate)
{
#ifdef WITH_RADIO_CACHE
  if(BitRate==Radio_Cache_BitRate) return 0;
#endif
#if RADIOLIB_VERSION_MAJOR >= 8
  int State=Radio.setBitRate(BitRate);
#else
  int State=Radio.setBitRate(0.001f*BitRate);
#endif
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_BitRate = BitRate;
#endif
  return 0; }

static int Radio_setFrequencyDeviation(uint32_t FreqDev)
{
#ifdef WITH_RADIO_CACHE
  if(FreqDev==Radio_Cache_FreqDev) return 0;
#endif
#if RADIOLIB_VERSION_MAJOR >= 8
  int State=Radio.setFrequencyDeviation(FreqDev);
#else
  int State=Radio.setFrequencyDeviation(0.001f*FreqDev);
#endif
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_FreqDev = FreqDev;
#endif
  return 0; }

static int Radio_setRxBandwidth(uint32_t RxBandwidth)
{
#ifdef WITH_RADIO_CACHE
  if(RxBandwidth==Radio_Cache_RxBandwidth) return 0;
#endif
#if RADIOLIB_VERSION_MAJOR >= 8
  int State=Radio.setRxBandwidth(RxBandwidth);
#else
  int State=Radio.setRxBandwidth(0.001f*RxBandwidth);
#endif
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_RxBandwidth = RxBandwidth;
#endif
  return 0; }

static int Radio_setPreambleLength(uint16_t PreambleLength)
{
#ifdef WITH_RADIO_CACHE
  if(PreambleLength==Radio_Cache_PreambleLength) return 0;
#endif
  int State=Radio.setPreambleLength(PreambleLength);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_PreambleLength = PreambleLength;
#endif
  return 0; }

static int Radio_setSyncWord(uint8_t *SyncWord, uint8_t SyncLen)
{
#ifdef WITH_RADIO_CACHE
  if((SyncLen==Radio_Cache_SyncLen) && (SyncLen<=sizeof(Radio_Cache_SyncWord)) && (memcmp(SyncWord, Radio_Cache_SyncWord, SyncLen)==0)) return 0;
#endif
  int State=Radio.setSyncWord(SyncWord, SyncLen);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  if(SyncLen<=sizeof(Radio_Cache_SyncWord))
  { memcpy(Radio_Cache_SyncWord, SyncWord, SyncLen);
    Radio_Cache_SyncLen = SyncLen; }
  else Radio_Cache_SyncLen = 0xFF;
#endif
  return 0; }

static int Radio_setSyncWord(uint8_t SyncWord)
{
#ifdef WITH_RADIO_CACHE
  if((Radio_Cache_SyncLen==1) && (Radio_Cache_SyncWord[0]==SyncWord)) return 0;
#endif
  int State=Radio.setSyncWord(SyncWord);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_SyncWord[0] = SyncWord;
  Radio_Cache_SyncLen = 1;
#endif
  return 0; }

static int Radio_setEncoding(uint8_t Encoding)
{
#ifdef WITH_RADIO_CACHE
  if(Encoding==Radio_Cache_Encoding) return 0;
#endif
  int State=Radio.setEncoding(Encoding);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_Encoding = Encoding;
#endif
  return 0; }

#ifdef WITH_SX1276
static int Radio_setCRC(bool Enable, bool Type=false)
{
#ifdef WITH_RADIO_CACHE
  if((Radio_Cache_CRCMode==0) && (Enable==Radio_Cache_CRCEnable) && (Type==Radio_Cache_CRCType)) return 0;
#endif
  int State=Radio.setCRC(Enable, Type);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_CRCMode = 0;
  Radio_Cache_CRCEnable = Enable;
  Radio_Cache_CRCType = Type;
#endif
  return 0; }
#endif

#ifdef WITH_SX1262
static int Radio_setCRC(uint8_t Len, uint16_t Initial=0x1D0F, uint16_t Polynomial=0x1021, bool Inverted=true)
{
#ifdef WITH_RADIO_CACHE
  if((Radio_Cache_CRCMode==1) && (Len==Radio_Cache_CRCLen) && (Initial==Radio_Cache_CRCInitial) &&
     (Polynomial==Radio_Cache_CRCPolynomial) && (Inverted==Radio_Cache_CRCInverted)) return 0;
#endif
  int State=Radio.setCRC(Len, Initial, Polynomial, Inverted);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_CRCMode = 1;
  Radio_Cache_CRCLen = Len;
  Radio_Cache_CRCInitial = Initial;
  Radio_Cache_CRCPolynomial = Polynomial;
  Radio_Cache_CRCInverted = Inverted;
#endif
  return 0; }
#endif

static int Radio_fixedPacketLengthMode(uint8_t Len)
{
#ifdef WITH_RADIO_CACHE
  if((Radio_Cache_PacketMode==0) && (Len==Radio_Cache_PacketLen)) return 0;
#endif
  int State=Radio.fixedPacketLengthMode(Len);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_PacketMode = 0;
  Radio_Cache_PacketLen = Len;
#endif
  return 0; }

static int Radio_variablePacketLengthMode(uint8_t MaxLen)
{
#ifdef WITH_RADIO_CACHE
  if((Radio_Cache_PacketMode==1) && (MaxLen==Radio_Cache_PacketLen)) return 0;
#endif
  int State=Radio.variablePacketLengthMode(MaxLen);
  if(State) return State;
#ifdef WITH_RADIO_CACHE
  Radio_Cache_PacketMode = 1;
  Radio_Cache_PacketLen = MaxLen;
#endif
  return 0; }

// =======================================================================================================

static int Radio_SysSYNC(const uint8_t * &SYNC, uint8_t &PktLen, uint8_t SysID)
{ int SyncLen = FSK_RxPacket::SysSYNC(SYNC, PktLen, SysID);
#ifdef WITH_SX1276
  if(SysID==Radio_SysID_HDR && SyncLen>0)
  { PktLen=24;                                                    // SX1276 HDR: fixed 24-byte ADS-L packet
    if(SyncLen<3) SyncLen=3; }                                    // fixed mode includes the 0x18 byte in SYNC
#endif
  return SyncLen; }                                               // [bytes] Sync length

// =======================================================================================================
// Errors:
//   0 => RADIOLIB_ERR_NONE
//  -1 => RADIOLIB_ERR_UNKNOWN
//  -2 => RADIOLIB_ERR_CHIP_NOT_FOUND
// -20 => RADIOLIB_ERR_WRONG_MODEM

static int Radio_ConfigManchFSK(uint8_t PktLen, bool RxMode, const uint8_t *SYNC, uint8_t SYNClen=8)         // Radio setup for FLR/OGN/ADS-L
{ int ErrState=0; int State=0;
  uint32_t msDead=millis();
  // Radio.standby();
  // vTaskDelay(1);
#ifdef WITH_SX1276
  if(Radio.getActiveModem()!=RADIOLIB_SX127X_FSK_OOK)
  { State=Radio.setActiveModem(RADIOLIB_SX127X_FSK_OOK);
    if(State==0) Radio_Cache_Clear(); }
#endif
#ifdef WITH_SX1262
  if(Radio.getPacketType()!=RADIOLIB_SX126X_PACKET_TYPE_GFSK)
  { State=Radio.config(RADIOLIB_SX126X_PACKET_TYPE_GFSK);
    if(State==0) Radio_Cache_Clear(); }
#endif
  if(State) ErrState=State;
  State=Radio_setDataShaping(RADIOLIB_SHAPING_0_5);                 // [BT]   FSK modulation shaping
  if(State) ErrState=State;
  State=Radio_setBitRate(100000);                                   // [bps] 100kbps, Manchester encoded on air at 50kbps
  if(State) ErrState=State;
  State=Radio_setFrequencyDeviation(50000);                         // [Hz] +/-50kHz deviation
  if(State) ErrState=State;
#ifdef WITH_SX1262
  State=Radio_setRxBandwidth(234300);                               // [Hz] single-side bandwidth
  if(State) ErrState=State;
#endif
#if defined(WITH_SX1276) && defined(WITH_SX1276_AFC)
  if(RxMode)
  { State=Radio_setRxBandwidth(200000);                              // [Hz] bandwidth
    if(State) ErrState=State;
    State=Radio_setupAFC(250000);
    if(State) ErrState=State; }
#elif defined(WITH_SX1276)
  if(RxMode)
  { State=Radio_setRxBandwidth(200000);                              // [Hz] bandwidth
    if(State) ErrState=State; }
#endif
#ifdef WITH_SX1262
  State=Radio_setPreambleLength(RxMode?0:16);                       // [bits] minimal preamble
#endif
#ifdef WITH_SX1276
  State=Radio_setPreambleLength(RxMode?8:16);                       // [bits] minimal preamble
#endif
  if(State) ErrState=State;
  State=Radio_setSyncWord((uint8_t *)SYNC, SYNClen);                // SYNC sequence: 8 bytes which is equivalent to 4 bytes before Manchester encoding
  if(State) ErrState=State;
  State=Radio_setEncoding(RADIOLIB_ENCODING_NRZ);                   //
  if(State) ErrState=State;
  State=Radio_setCRC(0, 0);                                         // disable CRC: we do it ourselves
  if(State) ErrState=State;
  State=Radio_fixedPacketLengthMode(PktLen*2);                      // [bytes] Fixed packet size mode
  if(State) ErrState=State;
#ifdef WITH_SX1276
  State=Radio.disableAddressFiltering();                            // don't want any of such features
  if(State) ErrState=State;
  // we could actually use: invertPreamble(true) // true=0xAA, false=0x55
  if(SYNC[0]==0x55)
    State = Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_SYNC_CONFIG, RADIOLIB_SX127X_PREAMBLE_POLARITY_55, 5, 5); // preamble polarity
  else if(SYNC[0]==0xAA)
    State = Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_SYNC_CONFIG, RADIOLIB_SX127X_PREAMBLE_POLARITY_AA, 5, 5); // preamble polarity
  State=Radio.setRSSIConfig(7, 0);                                  // set RSSI smoothing (3 bits) and offset (5 bits)
  if(State) ErrState=State;
#endif
#ifdef WITH_SX1262
  State=Radio_SetRxBoostedGainMode();
  if(State) ErrState=State;
#endif
  msDead = millis()-msDead; Radio_msDeadTime += msDead;
  // Serial.printf("Radio_ConfigManchFSK() %ums\n", msDead);
  return ErrState; }                                                   // this call takes 18-19 ms

static int ManchEncode(uint8_t *Out, const uint8_t *Inp, uint8_t InpLen) // Encode packet bytes as Manchester
{ int Len=0;
  for(int Idx=0; Idx<InpLen; Idx++)                // loop over bytes and encode usinglookup table
  { uint8_t Byte=Inp[Idx];                         // data byte to be encoded
    Out[Len++]=ManchesterEncode[Byte>>4];          // use lookup table to encode upper nibble
    Out[Len++]=ManchesterEncode[Byte&0x0F]; }      // encode lower nibble
  return Len; }                                    // returns number of bytes in the encoded packet

#ifdef WITH_SX1262
static int Radio_TxFSK(const uint8_t *Packet, uint8_t Len)
{ Radio_RXEN(0);
  uint32_t msDead=millis();
  uint32_t usTxTime=Radio.getTimeOnAir(Len);                             // [usec]
  Radio_TxCredit-=usTxTime/1000;
  int State=Radio.transmit((const uint8_t *)Packet, Len);                                 // transmit
  msDead = millis()-msDead; Radio_msDeadTime += msDead;
  LED_OGN_TX(20);
  return State; }                                                        // this call takes 15-16 ms although the actuall packet transmission only 5-6 ms
#endif

#ifdef WITH_SX1276
static int Radio_TxFSK(const uint8_t *Packet, uint8_t Len)
{ uint32_t msDead=millis();
  int State=Radio.startTransmit((const uint8_t *)Packet, Len);
  uint32_t usStart = micros();                                         // [usec] when transmission started
  uint32_t usTxTime=Radio.getTimeOnAir(Len);                           // [usec] predicted transmission time
   int32_t usLeft = usTxTime;                                          // [usec]
  Radio_TxCredit-=usTxTime/1000;
  for( ; ; )
  { uint32_t usTime = micros()-usStart;                                // [usec] time since transmission started
    usLeft = usTxTime-usTime;                                          // [usec] time left till the end of packet
    if(Radio_IRQ()) break;                                 // raised IRQ => end-of-data
    // uint16_t Flags=Radio.getIRQFlags(); if(Flags & RADIOLIB_SX127X_CLEAR_IRQ_FLAG_TX_DONE) break;
    if(usLeft>1500) { vTaskDelay(1); continue; }
    if(usLeft<(-40)) break;
    taskYIELD(); }
  // State=Radio.finishTransmit();                         // adds a long delay and leaves a significant tail
  // Radio.clearIRQFlags();
  Radio.standby();
  Radio.clearIrqFlags(RADIOLIB_SX127X_FLAGS_ALL);
  // uint8_t RegPktLen = Radio.mod->SPIreadRegister(RADIOLIB_SX127X_REG_PAYLOAD_LENGTH_FSK);
  // uint8_t RegFixed = Radio.mod->SPIreadRegister(RADIOLIB_SX127X_REG_PACKET_CONFIG_1);
  // uint8_t RegDIO1 = Radio.mod->SPIreadRegister(RADIOLIB_SX127X_REG_DIO_MAPPING_1);
  // Serial.printf("Radio_TxFSK(, %d) usTxTime:%d, usLeft:%d [%d:%02X:%02X]\n", Len, usTxTime, usLeft, RegPktLen, RegFixed, RegDIO1);
  msDead = millis()-msDead; Radio_msDeadTime += msDead;
  LED_OGN_TX(20);
  return State; }
#endif

static uint8_t Radio_TxPacket[96];                 // Manchester-encoded packet just before transmission
static uint8_t Radio_RxPacket[96];                 // Manchester-encoded packet just after reception

static int Radio_TxManchFSK(const uint8_t *Packet, uint8_t Len)          // transmit a packet using Manchester encoding
{ int TxLen=ManchEncode(Radio_TxPacket, Packet, Len);                    // Manchester encode
  return Radio_TxFSK(Radio_TxPacket, TxLen); }

// =======================================================================================================

// Radio setup for PilotAware: GFSK, 38.4kbps, +/-12.5kHz and ADS-L/OGN LDR
static int Radio_ConfigLDR(uint8_t PktLen=PAW_Packet::Size+7, bool RxMode=0, const uint8_t *SYNC=SYNC_LDR, uint8_t SYNClen=2)
{ int ErrState=0; int State=0;
  uint32_t msDead = millis();
#ifdef WITH_SX1276
  if(Radio.getActiveModem()!=RADIOLIB_SX127X_FSK_OOK)
  { State=Radio.setActiveModem(RADIOLIB_SX127X_FSK_OOK);
    if(State==0) Radio_Cache_Clear(); }
#endif
#ifdef WITH_SX1262
  if(Radio.getPacketType()!=RADIOLIB_SX126X_PACKET_TYPE_GFSK)
  { State=Radio.config(RADIOLIB_SX126X_PACKET_TYPE_GFSK);
    if(State==0) Radio_Cache_Clear(); }
#endif
  if(State) ErrState=State;
  State=Radio_setDataShaping(RADIOLIB_SHAPING_1_0);                 // [BT]   FSK modulation shaping
  if(State) ErrState=State;
  State=Radio_setBitRate(38400);                                    // [bps] 38.4kbps bit rate
  if(State) ErrState=State;
  State=Radio_setFrequencyDeviation(12500);                         // [Hz] +/-12.5kHz deviation
  if(State) ErrState=State;
  State=Radio_setRxBandwidth(58600);                                // [Hz] 58.6kHz bandwidth
  if(State) ErrState=State;
#if defined(WITH_SX1276) && defined(WITH_SX1276_AFC)
  if(RxMode)
  { State=Radio_setupAFC(58600);
    if(State) ErrState=State; }
#endif
  State=Radio_setPreambleLength(RxMode?16:40);                      // [bits] very long preamble for Pilot-Aware
  if(State) ErrState=State;
  State=Radio_setSyncWord((uint8_t *)SYNC, SYNClen);                // SYNC sequence: 2 bytes, the rest we have to do in software
  if(State) ErrState=State;
  State=Radio_setEncoding(RADIOLIB_ENCODING_NRZ);
  if(State) ErrState=State;
  State=Radio_setCRC(0, 0);                                         // disable CRC: we do it ourselves
  if(State) ErrState=State;
  State=Radio_fixedPacketLengthMode(PktLen);                        // [bytes] Fixed packet size mode
  if(State) ErrState=State;
#ifdef WITH_SX1276
  State=Radio.disableAddressFiltering();                            // don't want any of such features
  if(State) ErrState=State;
  // we could actually use: invertPreamble(true) // true=0xAA, false=0x55
  // if(SYNC[0]==0x55)
  //   State = Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_SYNC_CONFIG, RADIOLIB_SX127X_PREAMBLE_POLARITY_55, 5, 5); // preamble polarity
  // else if(SYNC[0]==0xAA)
  // State = Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_SYNC_CONFIG, RADIOLIB_SX127X_PREAMBLE_POLARITY_AA, 5, 5); // preamble polarity
  State=Radio.invertPreamble(true);                                 // true=0xAA, false=0x55
  // State = Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_SYNC_CONFIG, RADIOLIB_SX127X_PREAMBLE_POLARITY_AA, 5, 5); // preamble polarity
  State=Radio.setRSSIConfig(7, 0);                                  // set RSSI smoothing (3 bits) and offset (5 bits)
  if(State) ErrState=State;
#endif
#ifdef WITH_SX1262
  State=Radio_SetRxBoostedGainMode();
  if(State) ErrState=State;
#endif
  msDead = millis()-msDead; Radio_msDeadTime += msDead;
  // Serial.printf("Radio_ConfigLDR() %ums\n", msDead);
  return ErrState; }                                                // this call takes 18-19 ms

static int Radio_TxLDR(const uint8_t *Packet, uint8_t PktSize=24)   // transmit a PilotAware packet
{ memcpy(Radio_TxPacket, SYNC_LDR+2, 6);                            // first copy the remaining 6 bytes of the pre-data part
  memcpy(Radio_TxPacket+6, Packet, PktSize);                        // copy packet to the buffer (internal CRC is already set)
  Radio_TxPacket[6+PktSize] = PAW_Packet::CRC8(Radio_TxPacket+6, PktSize); // add external CRC
  // Radio_TxCount[Radio_SysID_LDR]++;                              // this is counted in the Radio_Slot()
  return Radio_TxFSK(Radio_TxPacket, 6+PktSize+1); }                // send the packet out

#ifdef WITH_PAW
static int Radio_TxPAW(PAW_Packet &Packet)                          // transmit a PilotAware packet, which could be an ADS-L !
{ if(!Packet.isADSL()) Packet.Whiten();                             // whiten PAW packets, but not ADS-L
  return Radio_TxLDR(Packet.Byte, Packet.Size); }                   // very dirthy but needs to stay for now
#endif

static int Radio_TxLDR(const ADSL_Packet &Packet)                   // transmit an ADS-L packet
{ return Radio_TxLDR(&Packet.Version, Packet.TxBytes-3); }

// =======================================================================================================

static int Radio_ConfigHDR(uint8_t PktLen, bool RxMode, const uint8_t *SYNC, uint8_t SYNClen) // Radio setup for O-band ADS-L HDR
{ int ErrState=0; int State=0;
  uint32_t msDead = millis();
#ifdef WITH_SX1276
  if(PktLen==0) PktLen=24;                                      // SX1276: avoid variable-length HDR packets
#endif
#ifdef WITH_SX1276
  if(Radio.getActiveModem()!=RADIOLIB_SX127X_FSK_OOK)
  { State=Radio.setActiveModem(RADIOLIB_SX127X_FSK_OOK);
    if(State==0) Radio_Cache_Clear(); }
#endif
#ifdef WITH_SX1262
  if(Radio.getPacketType()!=RADIOLIB_SX126X_PACKET_TYPE_GFSK)
  { State=Radio.config(RADIOLIB_SX126X_PACKET_TYPE_GFSK);
    if(State==0) Radio_Cache_Clear(); }
#endif
  if(State) ErrState=State;
  State=Radio_setDataShaping(RADIOLIB_SHAPING_0_5);                 // [BT]   FSK modulation shaping
  if(State) ErrState=State;
  State=Radio_setBitRate(200000);                                   // [bps] 100kbps Manchester encoded to 200kbps
  if(State) ErrState=State;
  State=Radio_setFrequencyDeviation(50000);                         // [Hz] +/-50kHz deviation
  if(State) ErrState=State;
#ifdef WITH_SX1262
  State=Radio_setRxBandwidth(312000);                               // [Hz] bandwidth
  if(State) ErrState=State;
#endif
#if defined(WITH_SX1276) && defined(WITH_SX1276_AFC)
  if(RxMode)
  { State=Radio_setRxBandwidth(250000);                             // [Hz] bandwidth
    if(State) ErrState=State;
    State=Radio_setupAFC(250000);
    if(State) ErrState=State; }
#elif defined(WITH_SX1276)
  if(RxMode)
  { State=Radio_setRxBandwidth(250000);                             // [Hz] bandwidth
    if(State) ErrState=State; }
#endif
#ifdef WITH_SX1262
  State=Radio_setPreambleLength(RxMode?8:16);      ///              // [bits] minimal preamble
#endif
#ifdef WITH_SX1276
  State=Radio_setPreambleLength(RxMode?8:16);                       // [bits] minimal preamble
#endif
  if(State) ErrState=State;
  State=Radio_setSyncWord((uint8_t *)SYNC, SYNClen);                // SYNC sequence: 8 bytes which is equivalent to 4 bytes before M$
  if(State) ErrState=State;
  State=Radio_setEncoding(RADIOLIB_ENCODING_NRZ);                   //
  if(State) ErrState=State;
  State=Radio_setCRC(0, 0);                                         // disable CRC: we do it ourselves
  if(State) ErrState=State;
  if(PktLen>0)
    State=Radio_fixedPacketLengthMode(PktLen);                        // [bytes] Fixed packet size mode
  else
    State=Radio_variablePacketLengthMode(FSK_RxPacket::MaxBytes);     // variable packet size up to the size of the buffer
  if(State) ErrState=State;
#ifdef WITH_SX1276
  State=Radio.disableAddressFiltering();                            // don't want any of such features
  if(State) ErrState=State;
  // we could actually use: invertPreamble(true) // true=0xAA, false=0x55
  State = Radio.mod->SPIsetRegValue(RADIOLIB_SX127X_REG_SYNC_CONFIG, RADIOLIB_SX127X_PREAMBLE_POLARITY_AA, 5, 5); // preamble polar$
  State=Radio.setRSSIConfig(7, 0);                                  // set RSSI smoothing (3 bits) and offset (5 bits)
  if(State) ErrState=State;
#endif
#ifdef WITH_SX1262
  State=Radio_SetRxBoostedGainMode();
  if(State) ErrState=State;
#endif
  msDead = millis()-msDead; Radio_msDeadTime += msDead;
  return ErrState; }

static int Radio_TxHDR(const uint8_t *Packet, uint8_t Len)                // transmit a packet on the O-Band/HDR
{ return Radio_TxFSK(Packet, Len); }

// =======================================================================================================

// check if there is a new packet received:
static int Radio_Receive(uint8_t PktLen, uint8_t SysID, uint8_t Channel, TimeSync &TimeRef)
{ if(!Radio_IRQ()) return 0;                                             // use the IRQ line: not raised, then no received packet
  bool Manch = SysID<4 || SysID>=8;
  uint32_t msTime = millis();                                            // [ms] current system time
  FSK_RxPacket *RxPkt = FSK_RxFIFO.getWrite();                           // get place for a new packet in the queue
  int RxLen=Radio.getPacketLength();
#ifdef WITH_SX1262
  uint32_t PktStat = Radio.getPacketStatus();                            // get RSSI of the packet
  Random.RX += PktStat;
  RxPkt->RSSI = PktStat;                                                 // [-0.5dBm] average RSSI on the packet
  // float RSSI    = Radio.getRSSI();
  // RxPkt->RSSI = floorf(RSSI*(-2)+0.5);
  // Random.RX += RxPkt->RSSI;
#endif
#ifdef WITH_SX1276
  RxPkt->RSSI = Radio.mod->SPIgetRegValue(RADIOLIB_SX127X_REG_RSSI_VALUE_FSK);
  // float FreqErr = Radio.getAFCError();
  Random.RX += RxPkt->RSSI;
  // RxPkt->SNR  = 0;
#endif
  XorShift64(Random.Word);
  // RxPkt->PosTime = TimeRef.sysTime;                                      // [ms]
  RxPkt->msTime = (int32_t)(msTime-TimeRef.sysTime);                     // [ms] time since the reference PPS
  RxPkt->Time = TimeRef.UTC;                                             // [sec] UTC PPS
  if(RxPkt->msTime<0) { RxPkt->msTime+=1000; RxPkt->Time--; }
  RxPkt->SNR  = 0; // PktStat>>8;                                        // this should be SYNC RSSI but it does not fit this way
  uint8_t RxPktLen=PktLen; if(!Manch && PktLen==0) RxPktLen=RxLen;
  if(Manch)                                                              // if Manchester encoding expected
  { Radio.readData(Radio_RxPacket, PktLen*2);                              // read packet from the Radio
    // Radio.startReceive();
    uint8_t PktIdx=0;
    for(uint8_t Idx=0; Idx<PktLen; Idx++)                                  // loop over packet bytes
    { uint8_t ByteH = Radio_RxPacket[PktIdx++];
      ByteH = ManchesterDecode[ByteH]; uint8_t ErrH=ByteH>>4; ByteH&=0x0F; // decode Manchester, detect errors
      uint8_t ByteL = Radio_RxPacket[PktIdx++];
      ByteL = ManchesterDecode[ByteL]; uint8_t ErrL=ByteL>>4; ByteL&=0x0F; // second nibble
      RxPkt->Data[Idx]=(ByteH<<4) | ByteL;                               // fill Data
      RxPkt->Err [Idx]=(ErrH <<4) | ErrL ; }                             // and Manchester errors
    RxPkt->Bytes=PktLen; }
  else                                                                   // if no Manchester encoding expected
  { Radio.readData(RxPkt->Data, RxPktLen);                               // get packet into the Data
    // Radio.startReceive();
    memset(RxPkt->Err, 0, RxPktLen);
    RxPkt->Bytes=RxPktLen; }                                               // [bytes] actual packet size
  RxPkt->Manchester = Manch;
  RxPkt->Channel = Channel;                                              // Radio channel
#ifdef DEBUG_RX
  if( /* SysID==Radio_SysID_LDR && */ xSemaphoreTake(CONS_Mutex, 20))
  { Serial.printf("RadioRx: Sys:%02X [%02d%c]/%d #%d %+6.1fdBm ",
       SysID, PktLen, Manch?'m':'_', RxLen, Channel, -0.5*RxPkt->RSSI);
    for(uint8_t Idx=0; Idx<RxPkt->Bytes; Idx++)
    { Serial.printf("%02X", RxPkt->Data[Idx]); }
    Serial.printf("\n");
    xSemaphoreGive(CONS_Mutex); }
#endif
  RxPkt->SysID   = SysID;                                                // Radio-system-ID
  SysID = RxPkt->DecodeSysID();
  Radio_RxCount[SysID]++;
  uint8_t ManchErr=RxPkt->ErrCount();
  if(SysID>=8 || ManchErr>=16) return 0;
  LED_OGN_RX(10);
#ifdef DEBUG_RX
  if(xSemaphoreTake(CONS_Mutex, 20))
  { Serial.printf("RadioRx: %5.3fs [#%d:%d:%2d:%c%d] %+6.1fdBm ",
             1e-3*millis(), Channel, SysID, PktLen, Manch?'M':'_', ManchErr, -0.5*RxPkt->RSSI);
    for(uint8_t Idx=0; Idx<RxPkt->Bytes; Idx++)
    { Serial.printf("%02X", RxPkt->Data[Idx]); }
    if(SysID==Radio_SysID_OGN) { Serial.printf(" (%d)", LDPC_Check((const uint32_t *)RxPkt->Data)); }
    if(SysID==Radio_SysID_ADSL) { Serial.printf(" (%06X)", ADSL_Packet::checkCRC24(RxPkt->Data, 24)); }
    if(SysID==Radio_SysID_HDR) { Serial.printf(" (%06X)", ADSL_Packet::checkCRC24(RxPkt->Data, 24)); }
    Serial.printf("\n");
    xSemaphoreGive(CONS_Mutex); }
#endif
  FSK_RxFIFO.Write();                                                    // complete the write into the queue of received packets
  return 1; }

static float Radio_liveRSSI(void)  // read the current RSSI level (assume we are already in receive mode)
{
#ifdef WITH_SX1262
  return Radio.getRSSI(false);     // not for last packet but the live RSSI
#endif
#ifdef WITH_SX1276
  return Radio.getRSSI(false, true); // not for packet, skip switching to receive
#endif
}

// keep receiving packets for a given time [ms] - put received packets into FSK_RxFIFO
static int Radio_Receive(uint32_t msTimeLen, uint8_t PktLen, uint8_t SysID, uint8_t Channel, TimeSync &TimeRef)
{ if(msTimeLen>500) msTimeLen=500;
  uint32_t msStart = millis();                                     // [ms] start of the slot
  int PktCount=0;
  for( ; ; )
  { vTaskDelay(1);                                                 // wait 1ms
    PktCount+=Radio_Receive(PktLen, SysID, Channel, TimeRef);      // check if a packet has been received
    uint32_t Now = millis();
    uint32_t msTime = Now-msStart;                                 // [ms] time since start
    if(msTime>=msTimeLen) break; }                                 // [ms] when reached the requesten time length then stop
  Radio_BkgRSSI+=Radio_BkgUpdate*(Radio_liveRSSI()-Radio_BkgRSSI); // [dBm] measure the noise level at the end of the slot and average
  uint32_t msLive = millis()-msStart; Radio_msLiveTime+=msLive;
  return PktCount; }                                               // return number of received packets

// =======================================================================================================

static void Radio_ConfigSysID(uint8_t SysID, uint8_t PktLen, bool RxMode, const uint8_t *SYNC, uint8_t SyncLen)
{ bool Manch = SysID<4 || SysID>=8;                              // 0,1,2 are Manchester-encoded
  // if(RxMode==0 && SysID==Radio_SysID_LDR) PktLen+=7;             // a hack for LDR !
  if(Manch) Radio_ConfigManchFSK(PktLen, RxMode, SYNC, SyncLen);
  else if(SysID==Radio_SysID_LDR) Radio_ConfigLDR(PktLen, RxMode, SYNC, SyncLen);
  else if(SysID==Radio_SysID_HDR) Radio_ConfigHDR(PktLen, RxMode, SYNC, SyncLen); }

static void Radio_TxSysID(uint8_t SysID, const uint8_t *Packet, uint8_t PktLen)
{ bool Manch = SysID<4;
  if(Manch) Radio_TxManchFSK(Packet, PktLen);
  else if(SysID==Radio_SysID_LDR) Radio_TxLDR(Packet, PktLen);
  else if(SysID==Radio_SysID_HDR)
  { if(PktLen==0) PktLen=24;           // a hack for HDR variable size packet reception
    Radio_TxHDR(Packet, PktLen); }
}

// TX/RX slot for a Manchester-encoded protocol
static int Radio_Slot(uint8_t TxChannel, int16_t TxPower, uint32_t msTimeLen, const uint8_t *TxPacket, uint8_t TxSysID,
                      uint8_t RxChannel, uint8_t RxSysID, TimeSync &TimeRef)
{ // Serial.printf("Radio_Slot(#%d, %1.0fdBm, %dms, , %d, #%d, %d, )\n", TxChannel, TxPower, msTimeLen, TxSysID, RxChannel, RxSysID);
  uint8_t TxPktLen;
  uint8_t RxPktLen;
  const uint8_t *TxSYNC;
  const uint8_t *RxSYNC;
  int TxSyncLen = Radio_SysSYNC(TxSYNC, TxPktLen, TxSysID);       // get SYNC and packet length for the transmittion system
  // if(TxPktLen==0 && TxSysID==Radio_SysID_HDR) TxPktLen=24;        // a hack for variable HDR packet size
  int RxSyncLen = Radio_SysSYNC(RxSYNC, RxPktLen, RxSysID);       // get SYNC and packet length for the reception system
  if(TxSyncLen<=0 || RxSyncLen<=0) return 0;
  if(RxSysID==Radio_SysID_LDR) RxPktLen+=7;                         // a hack !
  bool SameChan = TxChannel==RxChannel;                             // same frequency channel
  uint32_t TxFreq = Radio_FreqPlan.getChanFrequency(TxChannel);     // [Hz] frequency for transmission
  uint32_t RxFreq = Radio_FreqPlan.getChanFrequency(RxChannel);     // [Hz] frequency for reception
#ifdef DEBUG_SLOT                                                   // print every slot for scheduling checks
  if(xSemaphoreTake(CONS_Mutex, 20))
  { Serial.printf("Radio_Slot: %dms, %s, Tx:%s:%d:%5.1fMHz:%1.0fdBm, Rx:%s:%d:%5.1fMHz\n",
              msTimeLen, TxPacket?"RX/TX":"RX/--",
              FSK_RxPacket::SysName(TxSysID), TxPktLen, 1e-6f*TxFreq, TxPower,
              FSK_RxPacket::SysName(RxSysID), RxPktLen, 1e-6f*RxFreq);
    xSemaphoreGive(CONS_Mutex); }
#endif
  int PktCount=0;
  uint32_t msStart = millis();                                      // [ms] note then slot starts
  Radio.standby();
  Radio_ConfigSysID(RxSysID, RxPktLen, 1, RxSYNC, RxSyncLen);       // configure for reception
  Radio_setFrequency(RxFreq);                                       // set frequency
  Radio_RXEN(1);
  Radio.startReceive();                                             // start receiving
  XorShift64(Random.Word);                                          // randomize
  if(TxPacket)                                                      // if there is packet to be sent out
  { int TxTime = Random.RX%msTimeLen;
    // if (msTimeLen == 50 || msTimeLen == 150) msTimeLen++;           // FIXME: dirty fix against div by zero
    // if(SameChan) { TxTime = 20+Random.RX%(msTimeLen-150); }
    //         else { TxTime = 25+Random.RX%(msTimeLen-50); }          // random time to wait before transmission
    if(TxTime>5)
      PktCount+=Radio_Receive(TxTime, RxPktLen, RxSysID, RxChannel, TimeRef); // keep receiving packets till transmission time
#ifdef WITH_LBT
    for(int TxThres=10 ; ; )                                        // listen-before-talk
    { if(!SameChan) break;                                          // not if channels are different
      uint32_t Now=millis();
      uint32_t msTime=Now-msStart; if(msTime+20>=msTimeLen) break; // how much time left before the end of slot ?
      float RSSI=Radio_liveRSSI(); Random.RX+=RSSI;                 // [dBm] Live RSSI
      if(RSSI<Radio_BkgRSSI+TxThres)                                // if RSSI lower than 10dB(+) above average
      { Radio_BkgRSSI+=Radio_BkgUpdate*(RSSI-Radio_BkgRSSI); break; } //then go for transmission
      XorShift64(Random.Word);                                      // but if higher than
      TxTime = 10+Random.RX%19;                                     // wait for a random time
      PktCount+=Radio_Receive(TxTime, RxPktLen, RxSysID, RxChannel, TimeRef); // and keep listen a bit more
      TxThres+=3; }
#endif
    Radio.standby();
    Radio_ConfigSysID(TxSysID, TxPktLen, 0, TxSYNC, TxSyncLen);        // configure for transmission
    Radio_setOutputPower(TxPower);                                     // set Tx power
    Radio_setFrequency(TxFreq);                                        // set frequency
    Radio_TxSysID(TxSysID, TxPacket, TxPktLen);                        // transmit packet
    Radio_TxCount[TxSysID]++;
    Radio.standby();
    Radio_ConfigSysID(RxSysID, RxPktLen, 1, RxSYNC, RxSyncLen);        // configure for reception
    Radio_setFrequency(RxFreq);                                        //
    Radio_RXEN(1);
    Radio.startReceive();
    if(Parameters.Verbose>=2)
    { uint32_t msTime = millis()-GPS_TimeSync.sysTime;
      uint8_t PktLen=24; if(TxPktLen) PktLen=TxPktLen;
      int Len=sprintf(Line, "<%10lu:%4d [%d:%d] #%d %3.1fdBm ",
          (unsigned long)GPS_TimeSync.UTC, msTime, TxSysID, PktLen, TxChannel, TxPower);
      for(uint8_t Idx=0; Idx<PktLen; Idx++)
      { Len+=Format_Hex(Line+Len, TxPacket[Idx]); }
      Line[Len++]='\n'; Line[Len]=0;
      // Serial.printf("Radio_Slot() %s", Line);
      SysLog_Line(Line, Len, 0, 20, 1);
    }
  }                                            // start receiving again
  uint32_t Now = millis();
  uint32_t msTime = Now-msStart;                                  // keep receiving till the end of slot
  if(msTimeLen>msTime)
    PktCount+=Radio_Receive(msTimeLen-msTime, RxPktLen, RxSysID, RxChannel, TimeRef);
  Radio.standby();
  return PktCount; }

// =======================================================================================================

// setup Radio for FANET or MESHT
static void Radio_ConfigLoRa(uint32_t BW, uint8_t SF, uint8_t PreambleLen, uint8_t Sync, uint8_t CRa)
{ uint32_t msDead=millis();
  // first switch to LoRa mode
#ifdef WITH_SX1262
  if(Radio.getPacketType()!=RADIOLIB_SX126X_PACKET_TYPE_LORA)
  { uint32_t msDead=millis();
    int State=Radio.config(RADIOLIB_SX126X_PACKET_TYPE_LORA);
    if(State==0) Radio_Cache_Clear(); }
  //          Spreadng Factor,   Bandwidth,               Coding Rate,  low-data-rate-optimize
  // int Ret1=Radio.setModulationParams(7, RADIOLIB_SX126X_LORA_BW_250_0, 4+CRa, RADIOLIB_SX126X_LORA_LOW_DATA_RATE_OPTIMIZE_OFF);
  //              Preamble length, CRC-type,      Payload (max) size, Header-Type,                           Invert-IQ
  // int Ret2=Radio.setPacketParams(PreambleLen, RADIOLIB_SX126X_LORA_CRC_ON, 80, RADIOLIB_SX126X_LORA_HEADER_EXPLICIT,
  //                       RADIOLIB_SX126X_LORA_IQ_STANDARD);
  // Serial.printf("Radio_ConfigLoRa(%d, 0x%02X, %d) Ret:%d:%d\n", PreambleLen, Sync, CRa, Ret1, Ret2);
#endif
#ifdef WITH_SX1276
  if(Radio.getActiveModem()!=RADIOLIB_SX127X_LORA)
  { int State=Radio.setActiveModem(RADIOLIB_SX127X_LORA);
    if(State==0) Radio_Cache_Clear(); }
#endif
#if RADIOLIB_VERSION_MAJOR >= 8
  Radio.setBandwidth(BW);
#else
  Radio.setBandwidth(0.001f*BW);
#endif
                                           // repeat setup for SX1262 or the LoRa config may not take effect
  Radio.setSpreadingFactor(SF);
  Radio.setCodingRate(4+CRa);
  Radio.invertIQ(false);
  Radio_setPreambleLength(PreambleLen);
  Radio.explicitHeader();
  Radio_setCRC(true);
#ifdef WITH_SX1262
  // Radio.setSyncWord((Sync&0xF0)|0x04, (Sync<<4)|0x04);
  // Radio.setSyncWord(Sync, 0x44);
  Radio_setSyncWord(Sync);
  Radio_SetRxBoostedGainMode();
#endif
#ifdef WITH_SX1276
  Radio_setSyncWord(Sync);
#endif
  msDead = millis()-msDead; Radio_msDeadTime+=msDead;
}

#ifdef WITH_MESHT
static void Radio_ConfigMESHT(uint8_t CRa=1) { Radio_ConfigLoRa(250000, 7, 16, 0x2B, CRa); } // 8 preamble symbols, SYNC=0x2B

static void Radio_TxMESHT(MESHT_Packet &Packet)           // transmit a MESHT packet
{ Radio_RXEN(0);
  uint32_t msDead=millis();
  Radio.transmit(Packet.Byte, Packet.Len);                // not clear, if we should wait here for the transmission to complete ?
  uint32_t usTxTime=Radio.getTimeOnAir(Packet.Len);       // [usec]
  Radio_TxCredit-=usTxTime/1000;
  msDead = millis()-msDead; Radio_msDeadTime+=msDead;
  LED_OGN_TX(20); }
#endif

#ifdef WITH_FANET

static int Radio_FANETrxPacket(TimeSync &TimeRef)                  // attemp to receive FANET packet
{ if(!Radio_IRQ()) return 0;
  uint32_t msTime = millis();                                      // [ms] current system time
  FANET_RxPacket *RxPkt = FNT_RxFIFO.getWrite();                   // get space in the queue for the new packet
  int PktLen    = Radio.getPacketLength();   // [bytes]            // packet size
  float RSSI    = Radio.getRSSI();           // [dBm]              // RSSI
  float SNR     = Radio.getSNR();            // [dB]               // SNR
  float FreqOfs = Radio.getFrequencyError(); // [Hz]               // freq. offset
  // Serial.printf("FANET: [%d] %3.1fdB %3.1fdBm %+4.1fkHz\n", PktLen, SNR, RSSI, 1e-3*FreqOfs);
  RxPkt->Flags  = 0;
  if(PktLen>RxPkt->MaxBytes) { PktLen=RxPkt->MaxBytes; RxPkt->badCRC=1; } // if packet size above what we expected
  if(Radio.readData(RxPkt->Byte, PktLen)!=RADIOLIB_ERR_NONE) RxPkt->badCRC=1; // get the packet from the Radio
  RxPkt->Len=PktLen;
#ifdef DEBUG_PRINT
  Serial.printf("FNT%06X [%d] %3.1fdB %3.1fdBm %+4.1fkHz %c\n",
           RxPkt->getAddr(), PktLen, SNR, RSSI, 1e-3*FreqOfs, RxPkt->badCRC?'-':'+');
#endif
  RxPkt->msTime  = msTime-TimeRef.sysTime;                         // [ms] time since the reference PPS
  RxPkt->sTime   = TimeRef.UTC;                                    // [sec] UTC PPS
  RxPkt->FreqOfs = floorf(0.1*FreqOfs+0.5);
  RxPkt->SNR     = floorf(SNR*4+0.5);
  RxPkt->RSSI    = floorf(RSSI+0.5);
  FNT_RxFIFO.Write();
  Radio_RxCount[Radio_SysID_FNT]++;
  LED_OGN_RX(10);
  return 1; }

static int Radio_RxFANET(uint32_t msTimeLen, TimeSync &TimeRef)    // FANET reception slot
{ uint32_t msStart = millis();                                     // [ms] start of the slot
  int PktCount=0;
  for( ; ; )
  { vTaskDelay(1);                                                 // wait 1ms
    PktCount+=Radio_FANETrxPacket(TimeRef);                        // check if a packet has been received
    uint32_t Now = millis();
    uint32_t msTime = Now-msStart;                            // [ms] time since start
    if(msTime>=msTimeLen) break; }                                 // [ms] when reached the requesten time length then stop
#ifdef WITH_SX1262
  Radio_BkgRSSI += Radio_BkgUpdate*(Radio.getRSSI(false)-Radio_BkgRSSI);      // [dBm] measure the noise level at the end of the slot and average
#endif
#ifdef WITH_SX1276
  Radio_BkgRSSI += Radio_BkgUpdate*(Radio.getRSSI(false, true)-Radio_BkgRSSI); // [dBm] measure the noise level at the end of the slot and average
#endif
  return PktCount; }                                               // return nuber of packets received

static void Radio_TxFANET(FANET_Packet &Packet)                    // transmit a FANET packet
{ // Serial.printf("FNT Tx[%d] %06X\n", Packet.Len, Packet.getAddr());
  uint32_t msDead = millis();
  Radio_RXEN(0);
  Radio.transmit(Packet.Byte, Packet.Len); Packet.Done=1;          // not clear, if we should wait here for the transmission to complete ?
  uint32_t usTxTime=Radio.getTimeOnAir(Packet.Len);                // [usec]
  Radio_TxCredit-=usTxTime/1000;
  Radio_TxCount[Radio_SysID_FNT]++;
  msDead = millis()-msDead; Radio_msDeadTime+=msDead;
  LED_OGN_TX(20); }

static void Radio_ConfigFANET(uint32_t BW=250000, uint8_t CRa=1) { Radio_ConfigLoRa(BW, 7, 5, 0xF1, CRa); } // 5 preamble symbols, SYNC=0xF1

/*
static void Radio_ConfigFANET(uint8_t CRa=4)                       // setup Radio for FANET
{                                                                  // first swith to LoRa mode
#ifdef WITH_SX1262
  if(Radio.getPacketType()!=RADIOLIB_SX126X_PACKET_TYPE_LORA)
  { int State=Radio.config(RADIOLIB_SX126X_PACKET_TYPE_LORA);
    if(State==0) Radio_Cache_Clear(); }
  //          Spreadng Factor,   Bandwidth,               Coding Rate,  low-data-rate-optimize
  Radio.setModulationParams(7, RADIOLIB_SX126X_LORA_BW_250_0, 4+CRa, RADIOLIB_SX126X_LORA_LOW_DATA_RATE_OPTIMIZE_OFF);
  //          Preamble length, CRC-type,      Payload (max) size, Header-Type,                    Invert-IQ
  Radio.setPacketParams(5, RADIOLIB_SX126X_LORA_CRC_ON, 40, RADIOLIB_SX126X_LORA_HEADER_EXPLICIT, RADIOLIB_SX126X_LORA_IQ_STANDARD);
#endif
#ifdef WITH_SX1276
  if(Radio.getActiveModem()!=RADIOLIB_SX127X_LORA)
  { int State=Radio.setActiveModem(RADIOLIB_SX127X_LORA);
    if(State==0) Radio_Cache_Clear(); }
#endif
  Radio.explicitHeader();
  Radio.setBandwidth(250.0);
  Radio.setSpreadingFactor(7);
  Radio.setCodingRate(4+CRa);
  Radio.invertIQ(false);
#ifdef WITH_SX1262
  Radio_setSyncWord(0xF1, 0x44);
#endif
#ifdef WITH_SX1276
  Radio_setSyncWord(0xF1);
#endif
  Radio_setPreambleLength(5);
  Radio_setCRC(true); }
*/

// reception slot with a possible transmission if TxPacket != NULL
static int Radio_FANETslot(uint32_t BW, uint32_t Freq, int16_t TxPower, uint32_t msTimeLen, FANET_Packet *TxPacket, TimeSync &TimeRef)
{ // Serial.printf("FANETslot: %6.3fMHz %dms %c\n", 1e-6*Freq, msTimeLen, TxPacket?'T':'r');
  uint32_t msStart = millis();                       // [ms]
  Radio.standby();
  Radio_ConfigFANET(BW);                               // setup for FANET, includes switching from FSK to LoRa
  Radio_setFrequency(Freq);                          // set frequency
  Radio_RXEN(1);
  Radio.startReceive();                                   // start receiving
  XorShift64(Random.Word);                           // randomize
  int PktCount=0;
  if(TxPacket)
  { uint32_t TxTime = 5;
    if(msTimeLen>35) TxTime+=Random.RX%(msTimeLen-35);   // random transmission time
    PktCount+=Radio_RxFANET(TxTime, TimeRef);            // keep receiving till transmission time
    Radio.standby();
    Radio_setOutputPower(TxPower);
    // uint32_t msTxTime=millis();
    Radio_TxFANET(*TxPacket);                            // transmit the packet
    // msTxTime = millis()-msTxTime;
    // Serial.printf("TxFANET: %dms @%dms [%d]\n", TxTime, msTxTime, TxPacket->Len);
    uint32_t Now = millis();
    uint32_t msTime = Now-msStart;
    if(msTime<msTimeLen) PktCount+=Radio_RxFANET(msTimeLen-msTime, TimeRef); }
  else
  { uint32_t Now = millis();
    uint32_t msTime = Now-msStart;
    if(msTime<msTimeLen) PktCount+=Radio_RxFANET(msTimeLen-msTime, TimeRef); }
  Radio.standby();
  return PktCount; }                                     // return number of received packets

#endif // WITH_FANET

// =======================================================================================================

#ifdef WITH_LORAWAN

// #include "lorawan.h"

LoRaWANnode WANdev;
static QueueHandle_t WAN_RegisterQueue=0;
static volatile bool WAN_Ready=false;
static volatile bool WAN_HasAppKey=false;
static volatile uint8_t WAN_RegisterStatus=0;        // 0 idle, 1 pending, 2 saved, 3 save error
static uint8_t  WAN_RxPacket[LoRaWANnode::MaxPacketSize];
static uint32_t WAN_RespTick=0;                      // [ms] expected response time
static uint8_t  WAN_RxWindow=0;                      // 0:none, 1:RX1, 2:RX2
static uint32_t WAN_LastTxTime=0;                    // [ms]
static bool     WAN_Retry=false;                     // retry after a busy LoRa channel
static uint8_t  WAN_SF=7;                            // selected uplink spreading factor, retained for RX1

bool Radio_LoRaWANInit(void)
{ if(WAN_RegisterQueue) return true;
  WAN_RegisterQueue=xQueueCreate(1, 16);
  return WAN_RegisterQueue!=0; }

bool Radio_LoRaWANReady(void) { return WAN_Ready; }
bool Radio_LoRaWANHasAppKey(void) { return WAN_Ready && WAN_HasAppKey; }
uint8_t Radio_LoRaWANRegisterStatus(void) { return WAN_RegisterStatus; }

bool Radio_LoRaWANRegister(const uint8_t *AppKey)
{ if(!AppKey || !WAN_Ready || !WAN_RegisterQueue) return false;
  WAN_RegisterStatus=1;
  if(xQueueOverwrite(WAN_RegisterQueue, AppKey)!=pdPASS)
  { WAN_RegisterStatus=3; return false; }
  return true; }

#ifdef WITH_LORAWAN_DEBUG
static void Radio_LoRaWANDebugTime(const char *Event, uint32_t Tick)
{ uint32_t UTC=0;
  uint32_t FracTime=0;
  TimeSync_Time(UTC, FracTime, Tick);
  int32_t RefAge=(int32_t)(Tick-GPS_TimeSync.sysTime);
  printf("LoRaWAN UTC event=%s time=%lu.%03lu valid=%u ref=%lu/%lu age=%ld\n",
         Event, (unsigned long)UTC, (unsigned long)FracTime,
         GPS_TimeSync.UTC!=0, (unsigned long)GPS_TimeSync.UTC,
         (unsigned long)GPS_TimeSync.sysTime, (long)RefAge); }
#endif

static uint32_t Radio_TxLoRaWAN(uint8_t *Packet, uint8_t PktLen)
{ // Serial.printf("WAN Tx[%d]\n", PktLen);
  Radio_RXEN(0);
  uint32_t msDead=millis();
#ifdef WITH_LORAWAN_DEBUG
  uint32_t Start=millis();
  Radio_LoRaWANDebugTime("TX_START", Start);
#endif
  int State=Radio.transmit(Packet, PktLen);
  uint32_t Done=millis();
  Radio_msDeadTime += Done-msDead;
#ifdef WITH_LORAWAN_DEBUG
  printf("LoRaWAN TX len=%u start=%lu end=%lu dur=%lu result=%d\n",
         PktLen, (unsigned long)Start, (unsigned long)Done,
         (unsigned long)(Done-Start), State);
  Radio_LoRaWANDebugTime("TX_END", Done);
#endif
  return Done;
}

static const uint32_t LoRaWAN_DownlinkLateGraceMs = 50; // [ms] tolerate downlink preamble starting this late after the scheduled window
static const int32_t LoRaWAN_RxPrepareMs          = 80; // [ms] allow the radio mode switch and RF slot to finish

static uint32_t Radio_LoRaWANHeaderDetectMs(uint8_t SF, uint32_t BW) // [ms] expected time to detect LoRa header
{ if(!BW || SF>12) return 0;
  uint32_t SymbolUs=(uint32_t)((((uint64_t)1<<SF)*1000000ULL+BW-1)/BW); // [usec]
  return (22UL*SymbolUs+999)/1000; } // [ms] preamble, sync, and explicit header, with a small symbol margin

static int Radio_RxLoRaWAN(uint8_t *Packet, uint8_t MaxPktLen, uint32_t msTimeLen, uint32_t msHeaderDeadline, float *RSSI=0, float *SNR=0, int32_t *FreqOfs=0)
{ uint32_t msStart=millis();
#ifdef WITH_LORAWAN_DEBUG
  Serial.printf("RxLoRaWAN( , [%d], %u, %u) T:%u [ms]\n", MaxPktLen, msTimeLen, msHeaderDeadline, msStart);
#endif
  int32_t HeaderLeft=(int32_t)(msHeaderDeadline-msStart);
  uint32_t msHeaderLen=HeaderLeft>0 ? (uint32_t)HeaderLeft : 0;
  if(msHeaderLen>msTimeLen) msHeaderLen=msTimeLen;
  Radio_RXEN(1);
  int RxState=Radio.startReceive();
  bool HeaderValid=false;
  bool PacketReady=false;
#ifdef WITH_LORAWAN_DEBUG
  Radio_LoRaWANDebugTime("RX_START", msStart);
  printf("LoRaWAN RX start:%lu max:%lu startResult:%d irqPin:%d flags:0x%08lx RSSI:%.1f\n",
         (unsigned long)msStart, (unsigned long)msTimeLen, RxState, Radio_IRQ(),
         (unsigned long)Radio.getIrqFlags(), Radio.getRSSI(false));
#endif
  for( ; ; )
  { vTaskDelay(1);
    uint32_t Now = millis();
    uint32_t msTime = Now-msStart;             // [ms] time since start
    if(Radio.checkIrq(RADIOLIB_IRQ_RX_DONE)>0)
    { PacketReady=true; break; }
    if(!HeaderValid && Radio.checkIrq(RADIOLIB_IRQ_HEADER_VALID)>0)
    { HeaderValid=true;
#ifdef WITH_LORAWAN_DEBUG
      Radio_LoRaWANDebugTime("RX_HEADER", Now);
      printf("LoRaWAN RX header valid T:%lu elapsed:%lu flags:0x%08lx\n",
             (unsigned long)Now, (unsigned long)msTime,
             (unsigned long)Radio.getIrqFlags());
#endif
      Radio.clearIrq(1UL<<RADIOLIB_IRQ_HEADER_VALID);
    }
    if(!HeaderValid && msTime>=msHeaderLen) break; // no valid LoRa header by the scheduled-window grace deadline
    if(msTime>=msTimeLen) break; }                 // packet tail still has the original receive deadline
  if(!PacketReady && Radio.checkIrq(RADIOLIB_IRQ_RX_DONE)>0) PacketReady=true; // catch RX_DONE at the timeout boundary
  if(!PacketReady)
  {
#ifdef WITH_LORAWAN_DEBUG
    uint32_t IrqFlags=Radio.getIrqFlags();
    float LiveRSSI=Radio.getRSSI(false);
    uint32_t ExitTick=millis();
    Radio_LoRaWANDebugTime("RX_EXIT", ExitTick);
    printf("LoRaWAN RX exit header:%u done:%u hdrErr:%u crcErr:%u timeout:%u flags:0x%08lx irqPin:%d RSSI:%.1f elapsed:%lu\n",
           HeaderValid, Radio.checkIrq(RADIOLIB_IRQ_RX_DONE)>0,
           Radio.checkIrq(RADIOLIB_IRQ_HEADER_ERR)>0,
           Radio.checkIrq(RADIOLIB_IRQ_CRC_ERR)>0,
           Radio.checkIrq(RADIOLIB_IRQ_TIMEOUT)>0,
           (unsigned long)IrqFlags, Radio_IRQ(), LiveRSSI,
           (unsigned long)(ExitTick-msStart));
#endif
    Radio.standby();
    Radio_RXEN(0);
    Radio_msLiveTime += millis()-msStart;
#ifdef WITH_LORAWAN_DEBUG
    printf("LoRaWAN RX timeout %s T:%lu\n",
        HeaderValid ? "after header" : "before any header", (unsigned long)millis());
#endif
    return 0; }     // return when no valid packet received

  int PktLen    = Radio.getPacketLength();          // [bytes]
  // Serial.printf("RxLoRaWAN: [%d]\n", PktLen);
  if(PktLen<=0 || PktLen>MaxPktLen)
  { Radio.standby();
    Radio_RXEN(0);
    Radio_msLiveTime += millis()-msStart;
    return 0; }
  if(RSSI) *RSSI = Radio.getRSSI();           // [dBm]
  if(SNR)  *SNR  = Radio.getSNR();            // [dB]
  if(FreqOfs) *FreqOfs = Radio.getFrequencyError(); // [Hz]
  Radio.readData(Packet, PktLen);
  Radio.standby();
  Radio_RXEN(0);
  Radio_msLiveTime += millis()-msStart;
#ifdef WITH_LORAWAN_DEBUG
  printf("LoRaWAN RX packet len=%d t=%lu RSSI=%.1f SNR=%.1f\n",
         PktLen, (unsigned long)millis(), RSSI ? *RSSI : 0.0f, SNR ? *SNR : 0.0f);
#endif
  return PktLen; } // return packet size when valid packet received

static void Radio_ConfigLoRaWAN(uint8_t Chan, bool TX, int16_t TxPower,
                                uint8_t CRa, uint8_t SF, uint32_t BW, uint32_t Freq=0)
{ uint32_t msDead = millis();
#ifdef WITH_SX1262
  if(Radio.getPacketType()!=RADIOLIB_SX126X_PACKET_TYPE_LORA)
  { int State=Radio.config(RADIOLIB_SX126X_PACKET_TYPE_LORA);
    if(State==0) Radio_Cache_Clear(); }
  //          Spreadng Factor,   Bandwidth,               Coding Rate,  low-data-rate-optimize
  // Radio.setModulationParams(7, RADIOLIB_SX126X_LORA_BW_125_0, 4+CRa, RADIOLIB_SX126X_LORA_LOW_DATA_RATE_OPTIMIZE_OFF);
  //          Preamble length, CRC-type,                                                Payload (max) size, Header-Type,
  // Radio.setPacketParams(8, TX?RADIOLIB_SX126X_LORA_CRC_ON:RADIOLIB_SX126X_LORA_CRC_OFF, 64, RADIOLIB_SX126X_LORA_HEADER_EXPLICIT,
  //                          TX?RADIOLIB_SX126X_LORA_IQ_STANDARD:RADIOLIB_SX126X_LORA_IQ_INVERTED);  // InvertIQ
#endif
#ifdef WITH_SX1276
  if(Radio.getActiveModem()!=RADIOLIB_SX127X_LORA)
  { int State=Radio.setActiveModem(RADIOLIB_SX127X_LORA);
    if(State==0) Radio_Cache_Clear(); }
#endif
  Radio.explicitHeader();
#if RADIOLIB_VERSION_MAJOR >= 8
  Radio.setBandwidth(BW);
#else
  Radio.setBandwidth(0.001f*BW);
#endif
  Radio.setSpreadingFactor(SF);
  Radio.setCodingRate(4+CRa);
  Radio.invertIQ(!TX);                         // uplink without I/Q inversion, downlink with inversion
#ifdef WITH_SX1262
  // Radio.setSyncWord(0x34, 0x44);
  Radio_setSyncWord(0x34);
#endif
#ifdef WITH_SX1276
  Radio_setSyncWord(0x34);
#endif
  Radio_setPreambleLength(8);
  Radio_setCRC(TX);                            // uplink with CRC, downlink without CRC

  msDead=millis()-msDead; Radio_msDeadTime+=msDead;

  const uint32_t BaseFreq = 867100000;         // [Hz]
  const uint32_t ChanStep =    200000;         // [Hz]
  Radio_setFrequency(Freq ? Freq : BaseFreq+ChanStep*Chan); // set channel or fixed RX2 frequency
  if(TX) Radio_setOutputPower(TxPower); }

// Decide whether an uplink fits in this slot and schedule an approaching receive window.
static bool Radio_LoRaWANSchedule(uint32_t SysTime, uint32_t msTime,
                                 uint32_t &SlotLen, bool &WANnearRx, bool HasOgnPacket)
{ XorShift64(Random.Word);
  uint32_t TxAge=SysTime-WAN_LastTxTime;                    // [ms]
  uint32_t TxAgeLimit=200000;                               // [ms] less frequent TTN position while on the ground
  bool InFlight = Flight.inFlight();
  if(InFlight) TxAgeLimit = LookOut_AlarmLevel==0 ? 20000:50000; // [ms] more frequent TTN positions while in flight
  TxAgeLimit+=Random.Word%19999;                            // [ms] randomize by 0..20sec
  bool WANtx=0;
  if((WAN_Retry || TxAge>TxAgeLimit) && WANdev.Enable && Parameters.TxWAN && Radio_FreqPlan.Plan<=1)
  { if(WANdev.State==0 || (WANdev.State==2 && HasOgnPacket)) WANtx=1; }
  if(WANtx)         // if decision to transmit then stop the time slot a bit earlier
  { WAN_SF=9; if(InFlight) WAN_SF=7;
    if(WAN_SF==7)
    { if(SlotLen>150) SlotLen-=100;
                 else WANtx=false; }
    if(WAN_SF==9)
    { if(SlotLen>300) SlotLen-=250;
                 else WANtx=false; }
  }
  else if((WANdev.State==1 || WANdev.State==3) && WAN_RxWindow)  // if waiting for a reply
  { int32_t RespLeft=(int32_t)(WAN_RespTick-(uint32_t)millis()); // and the reply time getting close
    if(RespLeft<1000)                                            //
    { int32_t UntilPrepare = RespLeft-LoRaWAN_RxPrepareMs;       // [ms]
      if(UntilPrepare<=0)
      { SlotLen=20; WANnearRx=1; }                          // short FSK slot, then enter the WAN receive window
      else
      { SlotLen=(uint32_t)UntilPrepare;
        if(SlotLen<100) WANnearRx=1; }
#ifdef WITH_LORAWAN_DEBUG
      printf("LoRaWAN RX%u schedule T:%lu due:%lu left:%ld slot:%lu prepare:%ld [ms]\n",
             WAN_RxWindow, (unsigned long)millis(), (unsigned long)WAN_RespTick,
             (long)RespLeft, (unsigned long)SlotLen, (long)LoRaWAN_RxPrepareMs);
#endif
    }
  }
  return WANtx; }  // return the decision to transmit a packet

static void Radio_LoRaWANService(bool WANtx, const OGN_Packet *OGN)
{ bool WAN_SaveNeeded=0;
  if(WANtx)                                                 // if the Service was called for transmission
  { XorShift64(Random.Word);                                // random
    if(WANdev.State==0)                                     // if not-joined state
      WANdev.Chan=5+(Random.RX%3);                          // EU868 OTAA joins use default channels 868.1/868.3/868.5 MHz
    else WANdev.Chan=Random.RX&7;                           // after joining, use TTN's full 867.1-868.5 MHz channel set
    uint8_t CRa=1;                                          // LoRaWAN requires coding rate 4/5
#ifdef WITH_LORAWAN_DEBUG
    printf("LoRaWAN TX setup chan:%u freq:%lu SF:%u BW=125 CR=4/5\n",
           WANdev.Chan, WAN_SF, (unsigned long)(867100000+200000*WANdev.Chan));
#endif
    Radio_ConfigLoRaWAN(WANdev.Chan, 1, Parameters.TxPower, CRa, WAN_SF, 125000); // setup for LoRaWAN for transmission
    bool Busy=Radio.scanChannel()==RADIOLIB_LORA_DETECTED; // LoRa listen-before-talk
    if(Busy)
    { WAN_Retry=true; }
    else
    { WAN_Retry=false;
      int RespDelay=0;
      int TxPktLen=0;
      uint32_t WAN_TxDone=0;
      if(WANdev.State==0)                                     // if not joined yet
      { uint8_t *TxPacket; TxPktLen=WANdev.getJoinRequest(&TxPacket); // produce Join-Request packet
#ifdef WITH_LORAWAN_DEBUG
        printf("LoRaWAN join: TX request len=%d t=%lu\n", TxPktLen, (unsigned long)millis());
#endif
        WAN_TxDone=Radio_TxLoRaWAN(TxPacket, TxPktLen); WANdev.TxCount++;
        WAN_LastTxTime=millis();
#ifdef WITH_LORAWAN_DEBUG
        printf("LoRaWAN join: TX complete t=%lu\n", (unsigned long)WAN_TxDone);
#endif
        WANdev.WriteToNVS();                                 // persist DevNonce before the next possible reboot
        RespDelay=5000;                                       // transmit join-request packet
      }
      else if(WANdev.State==2)                                // if joined the network
      { // const uint8_t *PktData=0;                             // data to be transmitted
        //      if(OgnPacket1) PktData=OgnPacket1->Byte();
        // else if(OgnPacket2) PktData=OgnPacket2->Byte();
        // if(PktData)
        // { OGN1_Packet *OGN=(OGN1_Packet *)PktData; if(!OGN->Header.Encrypted) OGN->Dewhiten();
        if(OGN)                                              // if an OGN packet is provided
        { const uint8_t *PktData = OGN->Byte();
          uint8_t *TxPacket;
          bool Short=!OGN->Header.NonPos && !OGN->Header.Encrypted // decide if send a short (without header) or long format
                   && OGN->Header.AddrType==3 && OGN->Header.Address==(uint32_t)(getUniqueAddress()&0x00FFFFFF);
          bool ReqAck = Random.RX%17==0;
          if(Short)
          { TxPktLen=WANdev.getDataPacket(&TxPacket, PktData+4, 16, 1, ReqAck); }
          else
          { TxPktLen=WANdev.getDataPacket(&TxPacket, PktData, 20, 1, ReqAck); }
          WAN_TxDone = Radio_TxLoRaWAN(TxPacket, TxPktLen);  WANdev.TxCount++; // transmit the packet
          WAN_LastTxTime=millis();
          WANdev.WriteToNVS();                               // persist the uplink frame counter
          RespDelay=WANdev.getRxDelaySeconds()*1000;         // [ms]
        }
      }
      if(RespDelay)
      { uint32_t Time = WAN_TxDone ? WAN_TxDone : millis();
        WAN_RespTick=Time+RespDelay;
        WAN_RxWindow=1;
#ifdef WITH_LORAWAN_DEBUG
        printf("LoRaWAN TxDone:%lu RX1 scheduled:%lu due:%lu delay:%d [ms]\n",
               (unsigned long)WAN_TxDone, (unsigned long)Time, (unsigned long)WAN_RespTick, RespDelay);
#endif
      }
    }
  }

  bool WANrx=0;
  bool WANmissed=0;
  uint32_t Time=millis();
  int32_t RespLeft=(int32_t)(WAN_RespTick-Time);             // [ms] time left till the expected gateway response
  if((WANdev.State==1 || WANdev.State==3) && WAN_RxWindow)   // if wait-for-response state
  { if(RespLeft<=LoRaWAN_RxPrepareMs && RespLeft>=-100) WANrx=1;
    else if(RespLeft < -100) WANmissed=1; }
  if(WANrx)
  { uint8_t SF=WAN_SF;
    uint32_t BW=125000;
    uint32_t Freq=0;
    if(WAN_RxWindow==1)                                      // RX1 follows the uplink channel and DR offset
    { if(WANdev.State==1) SF=WAN_SF;                         // join-accept RX1 uses the join-request data rate
      else
      { uint8_t Offset=(WANdev.DLsetting>>4)&0x07;
        SF = WAN_SF+Offset; if(SF>12) SF=12; }
    }
    else                                                   // 2nd Rx-Window on 869.525MHz
    { SF=9; Freq=869525000; }                              // [Hz] TTN EU_863_870_TTN RX2: DR3/SF9
    uint32_t ConfigStart=millis();
    Radio_ConfigLoRaWAN(WANdev.Chan, 0, Parameters.TxPower, 1, SF, BW, Freq);  // LoRaWAN for reception
    uint32_t ConfigMs=millis()-ConfigStart;
    Time=millis();
    RespLeft=(int32_t)(WAN_RespTick-Time);
    int32_t msMaxTime=RespLeft+260;           // [ms] max. time to wait to receive a gateway reply
    if(msMaxTime<220) msMaxTime=220;
#ifdef WITH_LORAWAN_DEBUG
    printf("LoRaWAN RX%u open T:%lu due:%lu delta:%ld setup:%lu SF%u BW%lu Freq:%.3f max:%ld [ms]\n",
           WAN_RxWindow, (unsigned long)Time, (unsigned long)WAN_RespTick,
           (long)RespLeft, (unsigned long)ConfigMs, SF, (unsigned long)BW/1000,
           1e-6*(Freq ? Freq : 867100000+200000*WANdev.Chan),
           (long)msMaxTime);
#endif
    float RSSI=0; float SNR=0; int32_t FreqOfs=0;
    const uint32_t HeaderDeadline=WAN_RespTick+LoRaWAN_DownlinkLateGraceMs+Radio_LoRaWANHeaderDetectMs(SF, BW);
    int RxLen=Radio_RxLoRaWAN(WAN_RxPacket, sizeof(WAN_RxPacket), msMaxTime, HeaderDeadline, &RSSI, &SNR, &FreqOfs);
#ifdef WITH_LORAWAN_DEBUG
    printf("LoRaWAN RX%u Packet[%d] T:%lu [ms] %3.1fdBm, %3.1fdB, FreqOfs:%+d\n",
           WAN_RxWindow, RxLen, (unsigned long)millis(), RSSI, SNR, FreqOfs);
#endif
    bool WANaccepted=0;
    if(RxLen>0)
    { if(WANdev.State==1)
      {
#ifdef WITH_LORAWAN_DEBUG
        printf("LoRaWAN join: processing RX len=%d t=%lu\n", RxLen, (unsigned long)millis());
#endif
        int JoinResult=WANdev.procJoinAccept(WAN_RxPacket, RxLen);
#ifdef WITH_LORAWAN_DEBUG
        printf("LoRaWAN join: processing returned %d state=%u t=%lu\n", JoinResult, WANdev.State, (unsigned long)millis());
#endif
        WANaccepted=(JoinResult==0);
      }
      else if(WANdev.State==3) { WANdev.procRxData(WAN_RxPacket, RxLen); WANaccepted=(WANdev.State==2); }
      if(WANaccepted)
      { WANdev.RxCount++;
        WANdev.RxRSSI=(int8_t)RSSI;
        WANdev.RxSNR=(int8_t)(SNR*4);
        WANdev.LastRx=TimeSync_Time(); } }
    if(WANaccepted)
    { WAN_RxWindow=0;
      WANdev.RxSilent=0;
      WAN_SaveNeeded=1; }
    else if(WAN_RxWindow==1)                                 // no valid RX1: try RX2 one second later
    { WAN_RxWindow=2;
      WAN_RespTick+=1000; }
    else WANmissed=1;                                         // no valid response in either window
  }
  if(WANmissed && WAN_RxWindow==1)                           // if RX1 could not be used, still honor RX2
  { WANmissed=0;
    WAN_RxWindow=2;
    WAN_RespTick+=1000; }
  if(WANmissed)
  { WAN_RxWindow=0;
    WANdev.State--;                                           // return to joined or unjoined state for next uplink
    if(WANdev.State==2 && WANdev.TxConfirm)                   // only count a missed confirmed data probe, not join attempts or unconfirmed uplinks
    { WANdev.RxSilent++;
      if(WANdev.RxSilent>=60) WANdev.Disconnect(); } }
  if(WANmissed) WAN_SaveNeeded=1;
  if(WAN_SaveNeeded) WANdev.WriteToNVS();                     // store changed WAN RX state in flash
}

#endif

// =======================================================================================================

template <class Type>
 void Swap(Type &A, Type &B) { Type C=A; A=B; B=C; }

const int Slot1_Start =  450; // [ms]
const int Slot2_Start =  825; // [ms]
const int Slot2_End   = 1200; // [ms]

void Radio_Task(void *Parms)
{

  Radio_FreqPlan.setPlan(Parameters.FreqPlan);

#ifdef WITH_LORAWAN
  WANdev.Reset(getUniqueID());                        // set default LoRaWAN config.
  if(WANdev.ReadFromNVS()!=ESP_OK)                    // try to read setup from NVS and if fails:
  {
#ifdef WITH_LORAWAN_DEBUG
    if(xSemaphoreTake(CONS_Mutex, 100))
    { Serial.printf("LoRaWAN: no config in flash\n");
      xSemaphoreGive(CONS_Mutex); }
#endif
    WANdev.WriteToNVS(); }                            // then store the default in NVS
  // State 1 (waiting for Join-Accept) and state 3 (waiting for a data
  // response) are transient: their receive-window deadline only exists in
  // RAM.  Do not restore either state after a reset without its timer.
  bool WAN_Recovered=0;
  if(WANdev.State==1)
  { WANdev.State=0;                                      // start a fresh OTAA join
    WANdev.RxSilent=0;
    WAN_Recovered=1;
#ifdef WITH_LORAWAN_DEBUG
    printf("LoRaWAN: recovered Join-Req state after reset\n");
#endif
  }
  else if(WANdev.State==3)
  { WANdev.State=2;                                      // do not retransmit old data
    WAN_Recovered=1;
#ifdef WITH_LORAWAN_DEBUG
    printf("LoRaWAN: recovered pending data state after reset\n");
#endif
  }
  if(WAN_Recovered) WANdev.WriteToNVS();
  if(Parameters.hasAppKey())                          // if there is an AppKey in the Parameters
  { if(!Parameters.sameAppKey(WANdev.AppKey))         // if LoRaWAN key is different from the one in Parameters
    { WANdev.Reset(getUniqueID(), Parameters.AppKey); // then reset LoRaWAN to this key
      WANdev.Enable=1;
      WANdev.ABP=0;
      WANdev.WriteToNVS();                            // and save LoRaWAN config. to NVS
#ifdef WITH_LORAWAN_DEBUG
      if(xSemaphoreTake(CONS_Mutex, 100))
      { Serial.printf("LoRaWAN: OTAA reset & enable\n");
        // Format_String(CONS_UART_Write, "LoRaWAN: AppKey <- ");
        // Format_HexBytes(CONS_UART_Write, Parameters.AppKey, 16);
        // Format_String(CONS_UART_Write, " => ");
        // Format_SignDec(CONS_UART_Write, Err);
        // Format_String(CONS_UART_Write, "\n");
        xSemaphoreGive(CONS_Mutex); }
#endif
    }
    Parameters.clrAppKey();                           // clear the AppKey in the Parameters and save it to Flash
    Parameters.WriteToNVS(); }
/*
  else if(Parameters.hasAppSesKey() && Parameters.hasNetSesKey() && Parameters.DevAddr)
  { if(!Parameters.sameAppSesKey(WANdev.AppSesKey) || !Parameters.sameNetSesKey(WANdev.NetSesKey))
    { WANdev.Reset(getUniqueID());
      WANdev.Enable=1;
      WANdev.DevAddr=Parameters.DevAddr;
      memcpy(WANdev.AppSesKey, Parameters.AppSesKey, 16);
      memcpy(WANdev.NetSesKey, Parameters.NetSesKey, 16);
      WANdev.RxDelay = 1;                             // LoRaWAN default RECEIVE_DELAY1
      WANdev.State   = 2;
      WANdev.UpCount = 0;
      WANdev.DnCount = 0xFFFFFFFF;
      WANdev.TxOptLen = 0;
      WANdev.ABP=1;
      WANdev.WriteToNVS();                            // and save LoRaWAN config. to NVS
      xSemaphoreTake(CONS_Mutex, portMAX_DELAY);
#ifdef WITH_LORAWAN_DEBUG
      Serial.printf("LoRaWAN ABP (re)set\n");
#endif
      xSemaphoreGive(CONS_Mutex); }
    Parameters.clrAppSesKey(); Parameters.clrNetSesKey();
    Parameters.WriteToNVS(); }
*/
#endif

  WAN_HasAppKey=false;
  for(uint8_t Idx=0; Idx<16; Idx++)
    if(WANdev.AppKey[Idx]) { WAN_HasAppKey=true; break; }
  WAN_Ready=true;

  SPI.begin(Radio_PinSCK, Radio_PinMISO, Radio_PinMOSI);  // CLK, MISO, MOSI, CS given by the Radio contructor
#ifdef Radio_SckFreq
  SPI.setFrequency(Radio_SckFreq);
#endif

#ifdef Radio_PinEnable
  pinMode(Radio_PinEnable, OUTPUT);
  digitalWrite(Radio_PinEnable, HIGH);
  delay(10);
#endif

#ifdef WITH_SX1276
#if RADIOLIB_VERSION_MAJOR >= 8
  ConfigFSK_t RadioConfig = {};
  RadioConfig.frequency=868200000;
  RadioConfig.bitRate=100000;
  RadioConfig.frequencyDeviation=50000;
  RadioConfig.receiverBandwidth=234300;
  RadioConfig.power=14;
  RadioConfig.preambleLength=8;
  int State=Radio.beginFSK(RadioConfig);
#else
  int State = Radio.beginFSK(868.2,          100.0,           50.0,        234.3,           14,              8);
#endif
  if(State==0) Radio_Cache_Clear();
  Radio_ChipVersion = Radio.getChipVersion();
  if(State==RADIOLIB_ERR_NONE && Radio_ChipVersion==0x12) HardwareStatus.Radio=1;
                          // else LED_OGN_Red();
  Radio_ChipTemperature = Radio.getTempRaw()+Parameters.RFchipTempCorr;
#endif
#ifdef WITH_SX1262
#ifdef Radio_PinLDOEN
  // The T-Beam 1W gates power to the SX1262 and PA through this pin.
  pinMode(Radio_PinLDOEN, OUTPUT);
  digitalWrite(Radio_PinLDOEN, HIGH);
  delay(10);
#endif
#if RADIOLIB_VERSION_MAJOR >= 8
  Radio.tcxoVoltage=Radio_TCXOVoltageEnum();
  Radio.useRegulatorLDO=false;
  ConfigFSK_t RadioConfig = {};
  RadioConfig.frequency=868200000;
  RadioConfig.bitRate=100000;
  RadioConfig.frequencyDeviation=50000;
  RadioConfig.receiverBandwidth=234300;
  RadioConfig.power=0;
  RadioConfig.preambleLength=8;
  int State=Radio.beginFSK(RadioConfig);
#else
  // RadioLib 7 legacy arguments use MHz, kbps and kHz units.
  int State = Radio.beginFSK(868.2,          100.0,           50.0,        234.3,            0,              8,           Radio_TCXO_Voltage, 0);
#endif
  if(State==0) Radio_Cache_Clear();
  // Serial.printf("Radio.begin() => %d\n", State);
  if(State==RADIOLIB_ERR_NONE) HardwareStatus.Radio=1;
                          // else LED_OGN_Red();
  Radio_setFrequency(Radio_FreqPlan.BaseFreq);
#if RADIOLIB_VERSION_MAJOR < 8
  Radio_SetTCXO();
#endif
#ifdef Radio_PinRXEN                  // Wio-Tracker needs to control TX/RX switch explicitely
  pinMode(Radio_PinRXEN, OUTPUT);
  Radio_RXEN(1);
#endif
#if !defined(Radio_PinRXEN) || defined(Radio_DIO2_RF_SWITCH)
  Radio.setDio2AsRfSwitch();          // this is for "normal" modules, not sure if this should be set for Wio-Tracker ?
#endif
  Radio_SetRxBoostedGainMode();
  // Radio.setDio1Action(IRQcall);
#endif

  TimeSync &TimeRef = GPS_TimeSync;

  int Len=sprintf(Line, "RF chip %s%s detected", Radio_ChipType, HardwareStatus.Radio?"":" NOT");
#ifdef CONS_OUTPUT
  if(xSemaphoreTake(CONS_Mutex, 20))
  { Serial.println(Line);
    xSemaphoreGive(CONS_Mutex); }
#endif

  for( ; ; )                                                      // main task loop: infinite
  {
#ifdef WITH_LORAWAN
    uint8_t NewAppKey[16];
    if(WAN_RegisterQueue && xQueueReceive(WAN_RegisterQueue, NewAppKey, 0)==pdPASS)
    { LoRaWANnode Previous=WANdev;
      WANdev.Reset(getUniqueID(), NewAppKey);
      WANdev.Enable=1;
      WANdev.ABP=0;
      if(WANdev.WriteToNVS()==ESP_OK)
      { WAN_HasAppKey=true;
        WAN_RegisterStatus=2; }
      else
      { WANdev=Previous;
        WAN_RegisterStatus=3; } }
#endif
    if(!HardwareStatus.Radio) { vTaskDelay(1000); continue; }
    if(PowerMode==0) { Radio.standby(); Radio.sleep(); Radio_Cache_Clear(); vTaskDelay(5000); continue; }

    int PktCount=0;

    // TimeSync TimeRef;
    // xQueueReceive(Radio_SlotMsg, &TimeRef, 2000);              // wait for "new time slot" from the GPS

    // uint32_t msTime = millis()-TimeRef.sysTime;                // [ms] time since PPS
    // if(msTime>=1000) msTime-=1000;                             // [ms] correct if there was no PPS update
    uint32_t msTime = TimeRef.getFracTime(millis());
    uint32_t msTimeLeft = 0;
    if(Slot1_Start>msTime) msTimeLeft=Slot1_Start-msTime;                      // [ms] time left for the uplink slot
    // Serial.printf("HDR slot: %u:%4d => %3dms before direct\n", TimeRef.UTC, msTime, msTimeLeft); ///

    // msTime = millis()-TimeRef.sysTime;
    // msTime = TimeRef.getFracTime(millis());

#ifdef WITH_MESHT
    uint32_t FreqMSH = Radio_FreqPlan.getFreqMESHT();           // frequency to transmit Meshtastic
    if(msTimeLeft>=100 && FreqMSH && Parameters.TxMSHT && MSH_TxFIFO.Full())
    { Radio_ConfigMESHT();
      Radio_setFrequency(FreqMSH);
      MESHT_Packet *MSHpacket = MSH_TxFIFO.getRead();
      if(MSHpacket)
      { // Serial.printf("MESHT_Packet [%d] %5.1fMHz\n", MSHpacket->Len, 1e-6*FreqMSH);
        bool Busy = Radio.scanChannel()==RADIOLIB_LORA_DETECTED;
        if(!Busy)
        { Radio_TxMESHT(*MSHpacket);
          MSH_TxFIFO.Read(); }
        else
        { if(MSH_TxFIFO.Full()>1) MSH_TxFIFO.Read(); }
      }
    }
#endif

    msTime = TimeRef.getFracTime(millis());
    msTimeLeft = 0;
    if(Slot1_Start>msTime) msTimeLeft=Slot1_Start-msTime;         // [ms] time left for the M-Band slot

#ifdef WITH_FANET_SLOT
    uint32_t FreqFNT = Radio_FreqPlan.getFreqFANET();            // frequency to transmit FANET
    if(msTimeLeft>=50 && FreqFNT)
    { uint32_t BW=250000; if(Radio_FreqPlan.Plan>1) BW=500000; // [Hz] 250 or 500kHz
      Radio_ConfigFANET(BW);
      Radio_setFrequency(FreqFNT);
      Radio_RXEN(1);
      Radio.startReceive();
      for( ; ; )
      { PktCount+=Radio_FANETrxPacket(TimeRef);                  // any packet received ?
        if(FNT_TxFIFO.Full()) break;                             // when FANET packet to transmit, then stop this loop
        msTime = TimeRef.getFracTime(millis());
        if(msTime>=Slot1_Start) break;
        vTaskDelay(1); }
      FANET_Packet *FNTpacket = FNT_TxFIFO.getRead();            // get the FANET packet to transmit
      if(FNTpacket) { FNT_TxFIFO.Read(); if(!Parameters.TxFNT) FNTpacket=0; }
      XorShift64(Random.Word);
      int32_t msSlot = Slot1_Start-msTime;                               //
      // Serial.printf("FNT: %ds @%dms Left:%dms (%d)\n", TimeRef.UTC, msTime, msSlot, FNT_TxFIFO.Full());
      if(msSlot>40) PktCount+=Radio_FANETslot(BW, FreqFNT, Parameters.TxPower, msSlot, FNTpacket, TimeRef);
    }
    else
    { if(msTimeLeft>0) vTaskDelay(msTimeLeft); }
    // if(msTime<350)
    // { uint32_t msSlot = 380-msTime;
    //   uint32_t Freq = Radio_FreqPlan.getFreqFNT(TimeRef.UTC);
    //   if(Freq) Radio_FANETslot(Freq, Parameters.TxPower, msSlot, FNTpacket, TimeRef);
    //   else vTaskDelay(msSlot); }
    // else
#else
    uint32_t FreqHDR = Radio_FreqPlan.getFreqOBAND();
    if(msTimeLeft>=25 && FreqHDR)
    { uint8_t RxSysID = Radio_SysID_HDR;
      uint8_t RxChannel = 2;
      uint8_t RxPktLen;
      const uint8_t *RxSYNC;
      int RxSyncLen = Radio_SysSYNC(RxSYNC, RxPktLen, RxSysID);
      uint32_t RxFreq = Radio_FreqPlan.getChanFrequency(RxChannel);
      uint32_t msStart = millis();                                      // [ms] note then slot starts
      Radio.standby();
      Radio_ConfigSysID(RxSysID, RxPktLen, 1, RxSYNC, RxSyncLen);
      Radio_setFrequency(RxFreq);
      Radio_RXEN(1);
      Radio.startReceive();
      uint32_t msLive = millis();
      for( ; ; )
      { vTaskDelay(1);
        PktCount+=Radio_Receive(RxPktLen, RxSysID, RxChannel, TimeRef);
        if(ADSL_TxFIFO.Full()) break;                                  // break when an ADS-L packet for transmisson appears
        uint32_t Now = millis();
        uint32_t msTime = Now-msStart;                                 // [ms] time since start
        if(msTime>=msTimeLeft) break; }
      msLive = millis()-msLive; Radio_msLiveTime += msLive;
      Radio_BkgRSSI+=Radio_BkgUpdate*(Radio_liveRSSI()-Radio_BkgRSSI);
      const ADSL_Packet *AdslPacket = ADSL_TxFIFO.getRead();
      if(AdslPacket)
      { const uint8_t *TxPkt = &(AdslPacket->Version);
        uint32_t msTime = TimeRef.getFracTime(millis());
        // Serial.printf("HDR pkt: %u:%4ums Rx:%d\n", TimeRef.UTC, msTime, PktCount); ///
        if(msTime<Slot1_Start)
          PktCount+=Radio_Slot(RxChannel, Parameters.TxPower+13, Slot1_Start-msTime, TxPkt, RxSysID, RxChannel, RxSysID, TimeRef);
      }
    }
    else
    { if(msTimeLeft>0) vTaskDelay(msTimeLeft); }  // we could do something more useful here ?
#endif // WITH_FANET_SLOT

    /// debug print
    // if(xSemaphoreTake(CONS_Mutex, 20))
    // { Serial.printf("Radio: %10d:%8d %4dms\n", TimeRef.UTC, TimeRef.sysTime, msTime);
    //   xSemaphoreGive(CONS_Mutex); }

#if defined(WITH_FANET) && !defined(WITH_FANET_SLOT)
    FANET_Packet *FNTpacket = FNT_TxFIFO.getRead();              // get the FANET packet to transmit
    uint32_t FreqFNT = Radio_FreqPlan.getFreqFANET();            // frequency to transmit FANET
    if(FNTpacket && FreqFNT && Parameters.TxFNT)
    { uint32_t BW=250000; if(Radio_FreqPlan.Plan>1) BW=500000; // [Hz] 250 or 500kHz
      Radio_ConfigFANET(BW);
      Radio_setFrequency(FreqFNT);
      bool Busy = Radio.scanChannel()==RADIOLIB_LORA_DETECTED;
      if(!Busy)
      { Radio_TxFANET(*FNTpacket);
        FNT_TxFIFO.Read(); }
    }
    if(FNTpacket) FNT_TxFIFO.Read();
#endif

    OGN_TxPacket<OGN_Packet> *OgnPacket1 = OGN_TxFIFO.getRead();   // 1st OGN packet (possibly NULL)
    if(OgnPacket1) OGN_TxFIFO.Read();
    OGN_TxPacket<OGN_Packet> *OgnPacket2 = OGN_TxFIFO.getRead();   // 2nd OGN packet (possibly NULL)
    if(OgnPacket2) { OGN_TxFIFO.Read(); }
    //           else { OgnPacket2=OgnPacket1; }
    if(Random.RX&4) Swap(OgnPacket1, OgnPacket2);

    const ADSL_Packet *AdslPacket1 = ADSL_TxFIFO.getRead();              // 1st ADS-L packet (possibly empty)
    if(AdslPacket1) ADSL_TxFIFO.Read();
    const ADSL_Packet *AdslPacket2 = ADSL_TxFIFO.getRead();              // 2nd ADS-L packet (posisbly empty)
    if(AdslPacket2) { ADSL_TxFIFO.Read(); }
    //            else { AdslPacket2=AdslPacket1; }
    if(Random.RX&8) Swap(AdslPacket1, AdslPacket2);

#ifdef WITH_PAW
    const PAW_Packet *PawPacket = PAW_TxFIFO.getRead();
    if(PawPacket) PAW_TxFIFO.Read();
#endif

    bool EU = Radio_FreqPlan.Plan<=1;
    bool NZ = Radio_FreqPlan.Plan==4;

    const uint8_t *OGN_Pkt  = OgnPacket1  ? OgnPacket1->Byte()      : 0;  // OGN packet to be sent
    const uint8_t *ADSL_Pkt = AdslPacket1 ? &(AdslPacket1->Version) : 0;  // ADS-L packet to be sent
    int8_t  TxPwr = Parameters.TxPower;                                   //
    uint8_t TxProt = Radio_SysID_OGN;                                     // Tx protocol
    uint8_t RxProt = Radio_SysID_OGN_ADSL;                                // Rx protocol
    const uint8_t *TxPkt = 0;
    bool    Odd=0;
    uint8_t TxChan=0;
    uint8_t FLR_Chan  = Radio_FreqPlan.getChannel(TimeRef.UTC, 0, 0);     // what would be FLARM channel now
    uint8_t OGN_Chan  = Radio_FreqPlan.getChannel(TimeRef.UTC, 0, 1);     // what would be OGN channel now
    if(EU)                                                                // Europe
    { int Alt = (GPS_Altitude+GPS_GeoidSepar+5)/10;                       // [m] HAE
      TxChan = ADSL_HopChannel(TimeRef.UTC%60, Alt);                      // TxChan = 0..3
      if(TxChan>2) TxChan=2;
           if(TxChan==FLR_Chan) { TxPkt=ADSL_Pkt; TxProt=Radio_SysID_ADSL; RxProt=Radio_SysID_FLR_ADSL; }  // 0
      else if(TxChan==OGN_Chan) { TxPkt=OGN_Pkt;  TxProt=Radio_SysID_OGN;  RxProt=Radio_SysID_OGN_ADSL; }  // 1
      else                                                                                                 // 2 (or 3)
      { TxPwr+=13; TxPkt=ADSL_Pkt; TxProt=Radio_SysID_LDR;  RxProt=Radio_SysID_LDR;
#ifdef WITH_PAW
        if(PawPacket) TxPkt=PawPacket->Byte;
#endif
      }
    }
    else if(NZ)                                                            // New Zealand
    { TxChan = Radio_FreqPlan.HopChan1(TimeRef.UTC);
           if(TxChan==FLR_Chan) { TxPkt=ADSL_Pkt; TxProt=Radio_SysID_ADSL; RxProt=Radio_SysID_FLR_ADSL; }
      else if(TxChan==OGN_Chan) { TxPkt=OGN_Pkt;  TxProt=Radio_SysID_OGN;  RxProt=Radio_SysID_OGN_ADSL; }
      else    { TxPkt=ADSL_Pkt; TxProt=Radio_SysID_LDR;  RxProt=Radio_SysID_LDR; }
    }
    else                                                                   // US/Canda/Australia/South America
    { Odd = Count1s(TimeRef.UTC);
      TxPwr+=13; TxPkt=OGN_Pkt;
      if(Odd) { TxChan=FLR_Chan; TxProt=Radio_SysID_OGN; RxProt=Radio_SysID_FLR_ADSL; }
         else { TxChan=OGN_Chan; TxProt=Radio_SysID_OGN; RxProt=Radio_SysID_OGN_ADSL; }
    }

    msTime = TimeRef.getFracTime(millis());
    uint32_t SlotLen = Slot2_Start-msTime;            // [ms] make the first slot longer, closer to ADS-L primary slot
         if(SlotLen>800) SlotLen=800;
    else if(SlotLen<100) SlotLen=100;
    // Serial.printf("Slot #0: %u:%4d => %3dms\n", TimeRef.UTC, msTime, SlotLen); ///
    PktCount+=Radio_Slot(TxChan, TxPwr, SlotLen, TxPkt, TxProt, TxChan, RxProt, TimeRef);

    uint32_t SysTime = millis();                     // [ms] timer now
    msTime = TimeRef.getFracTime(SysTime);           // [ms] time since PPS
    SlotLen = Slot2_End-msTime;                      // [ms] time left before end of slot
    bool WANnearRx = 0;
    bool WANtx = false;
#ifdef WITH_LORAWAN
    WANtx=Radio_LoRaWANSchedule(SysTime, msTime, SlotLen, WANnearRx, OgnPacket1 || OgnPacket2);
#endif

    OGN_Pkt  = OgnPacket2  ? OgnPacket2->Byte()      : 0;
    ADSL_Pkt = AdslPacket2 ? &(AdslPacket2->Version) : 0;
    TxPwr = Parameters.TxPower;
    TxProt = Radio_SysID_OGN;
    RxProt = Radio_SysID_OGN_ADSL;
    TxPkt = 0;
    FLR_Chan  = Radio_FreqPlan.getChannel(TimeRef.UTC, 1, 0);
    OGN_Chan  = Radio_FreqPlan.getChannel(TimeRef.UTC, 1, 1);
    if(EU || NZ)
    { // if(TxChan==2) TxChan=0;
           if(TxChan==OGN_Chan) { TxPkt=OGN_Pkt;  TxProt=Radio_SysID_OGN;  RxProt=Radio_SysID_OGN_ADSL; }
      else if(TxChan==FLR_Chan) { TxPkt=ADSL_Pkt; TxProt=Radio_SysID_ADSL; RxProt=Radio_SysID_FLR_ADSL; }
      else    { if(EU) TxPwr+=13; TxPkt=ADSL_Pkt; TxProt=Radio_SysID_LDR;  RxProt=Radio_SysID_LDR; }
    }
    else
    { Odd = !Odd;
      TxPwr+=13; TxPkt=OGN_Pkt;
      if(Odd) { TxChan=FLR_Chan; TxProt=Radio_SysID_OGN; RxProt=Radio_SysID_FLR_ADSL; }
         else { TxChan=OGN_Chan; TxProt=Radio_SysID_OGN; RxProt=Radio_SysID_OGN_ADSL; }
    }

         if(SlotLen<(WANnearRx ? 20 : WANtx ? 50 : 100))
           SlotLen=WANnearRx ? 20 : WANtx ? 50 : 100;
    else if(SlotLen>400) SlotLen=400;
    // Serial.printf("Slot #1: %u:%4d => %3dms\n", TimeRef.UTC, msTime, SlotLen); ///
    PktCount+=Radio_Slot(TxChan, TxPwr, SlotLen, TxPkt, TxProt, TxChan, RxProt, TimeRef);

#ifdef WITH_SX1276
    Radio_ChipTemperature = Radio.getTempRaw()+Parameters.RFchipTempCorr;
#endif

#ifdef WITH_LORAWAN
    OGN1_Packet *OGN=0;
    if(OgnPacket1) OGN=&(OgnPacket1->Packet);
    if(!OGN && OgnPacket2) OGN=&(OgnPacket2->Packet);
    if(OGN && !OGN->Header.Encrypted) OGN->Dewhiten();
    Radio_LoRaWANService(WANtx, OGN);
#endif

    Radio_PktRate += Radio_PktUpdate*(PktCount-Radio_PktRate);
    Radio_TxCredit+= 10;                                // [ms]
    if(Radio_TxCredit>60000) Radio_TxCredit=60000;

    static uint32_t PktCountSum=0;
    PktCountSum += PktCount;
    // Serial.printf("Radio: %us %ums %dpkt\n", TimeRef.UTC, millis()-TimeRef.sysTime, PktCountSum);
    if(TimeRef.UTC%10!=5) continue; // only print every 10sec
    int LineLen=sprintf(Line,
     "Radio: Tx: %lu:%lu:%lu:%lu:%lu:%lu  Rx: %lu:%lu:%lu:%lu:%lu:%lu %lu:%lu  %lu:%lu:%lu:%lu:%lu:%lu  %3.1fdBm %lu+%lums %lu:%3.1f/s",
       (unsigned long)Radio_TxCount[0], (unsigned long)Radio_TxCount[1], (unsigned long)Radio_TxCount[2], (unsigned long)Radio_TxCount[4], (unsigned long)Radio_TxCount[5], (unsigned long)Radio_TxCount[6],
       (unsigned long)Radio_RxCount[0], (unsigned long)Radio_RxCount[1], (unsigned long)Radio_RxCount[2], (unsigned long)Radio_RxCount[4], (unsigned long)Radio_RxCount[5], (unsigned long)Radio_RxCount[6],
       (unsigned long)Radio_RxCount[8], (unsigned long)Radio_RxCount[9],
       (unsigned long)RxProc_Count[0], (unsigned long)RxProc_Count[1], (unsigned long)RxProc_Count[2], (unsigned long)RxProc_Count[4], (unsigned long)RxProc_Count[5], (unsigned long)RxProc_Count[6],
       Radio_BkgRSSI, (unsigned long)Radio_msLiveTime, (unsigned long)Radio_msDeadTime, (unsigned long)PktCountSum, Radio_PktRate /*, 0.001*Radio_TxCredit, */
       /* uxTaskGetStackHighWaterMark(NULL) */ );
             // FNT_TxFIFO.isCorrupt()?'!':'_', FNT_RxFIFO.isCorrupt()?'!':'_',
             // OGN_TxFIFO.isCorrupt()?'!':'_', ADSL_TxFIFO.isCorrupt()?'!':'_',
             // FSK_RxFIFO.isCorrupt()?'!':'_', PAW_TxFIFO.isCorrupt()?'!':'_');
#ifdef RADIO_SWITCH_DEBUG
    Serial.printf("Live:%u Dead:%u [ms] Packets:%u\n", Radio_msLiveTime, Radio_msDeadTime, PktCountSum);
#endif
    PktCountSum=0; Radio_msLiveTime=0; Radio_msDeadTime=0;
#ifdef CONS_OUTPUT
    if(Parameters.Verbose>0 && CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 30))
    { if(CONS_UART_Free()>LineLen) Serial.println(Line);
      xSemaphoreGive(CONS_Mutex); }
#endif
    Line[LineLen++]='\n'; Line[LineLen]=0;
    SysLog_Line(Line, LineLen, 0, 25, 1);
  }
}

// void Radio_Sleep(void)
// { Radio.standby();
//   Radio.sleep(); }

// =======================================================================================================

#endif // WITH_OGN
