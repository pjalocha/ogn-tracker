#include <stdint.h>

#include "hal.h"                      // Hardware Abstraction Layer

#include "proc.h"                     // PROC task: decode/correct received packets
#include "log.h"                      // LOG task: packet logging

#include "ogn.h"                      // OGN packet structures, encoding/decoding/etc.
#include "flarm.h"                    // CRC, error correction and $PXFLM NMEA
#include "ogn-radio.h"                // RF task: transmission and reception of radio packets
#include "gps.h"                      // GPS task: get own time and position, set the GPS baudrate and navigation mode

#include "fifo.h"

#ifdef WITH_ODID_RX
#include "odid_rx.h"
#endif

#ifdef WITH_SDLOG
#include "sdlog.h"
#endif
#ifdef WITH_APRS
#include "aprs.h"
#endif

#ifdef WITH_SOUND
#include "sound.h"
#endif

#ifdef WITH_GDL90
#include "gdl90.h"
static GDL90_HEARTBEAT GDL_HEARTBEAT;
static GDL90_GEOMALT   GDL_GEOMALT;
static GDL90_REPORT    GDL_REPORT;
#endif

#if defined(WITH_MOBILE) && defined(WITH_WIFI)
#include "mobile.h"
#endif

#ifdef WITH_MESHT
#include "mesht-proto.h"
#endif

// #define DEBUG_RID

#if defined(WITH_THINKNODE_M5) || defined(WITH_EPAPER)
uint8_t AlarmThresh = 4;              // 0: all alarms, 1: only 1 or higher, 2: only 2 or higher, 3: only three or higher, 4: all blocked
#elif defined(WITH_WIO_TRACKER)
uint8_t AlarmThresh = 0;
#else
const uint8_t AlarmThresh = 0;
#endif
uint8_t LookOut_AlarmLevel = 0;       // current alarm level, from Lookout, 0=no alarm
uint8_t GhostSilent = 0;              // if the Ghost-mode is silent

static const int32_t  GhostAltitudeMargin = 350; // [m]
static const uint32_t GhostAltitudeHold   = 30;  // [s] keep Ghost mode active after nearby traffic
static uint32_t GhostAltitudeAlertUntil = 0;

static void GhostAltitudeObserve(int32_t OtherAltitude, bool Valid, uint32_t RxTime, int32_t OwnAltitude)
{ if(!Valid) return;
  int32_t AltitudeDifference=OtherAltitude-OwnAltitude;
  if(AltitudeDifference<0) AltitudeDifference=-AltitudeDifference;
  if(AltitudeDifference<=GhostAltitudeMargin)
    GhostAltitudeAlertUntil=RxTime+GhostAltitudeHold; }

static bool GhostAltitudeActive(uint32_t Time)
{ return (int32_t)(GhostAltitudeAlertUntil-Time)>0; }

#ifdef WITH_LOOKOUT                   // traffic awareness and warnings
#include "lookout.h"
LookOut<32> Look;
#ifdef WITH_SOUND
const char *Dir[16] = { "N", "NNE", "NE", "NEE", "E", "SEE", "SE", "SSE", "S", "SSW", "SW", "SWW", "W", "NWW", "NW", "NNW" };
const char *RelDir[8] = { "A", "AR", "R", "BR", "B", "BL", "L", "AL" };

void Sound_TrafficWarn(const LookOut_Target *Tgt)
{ if(!Tgt) return;
  uint8_t WarnLevel = Tgt->WarnLevel;
  // uint16_t DistMargin = Tgt->DistMargin; // [0.5m]
  uint16_t TimeMargin = Tgt->TimeMargin; // [0.5s]
  uint16_t HorDist = Tgt->HorDist;       // [0.5]
  uint16_t Bearing = Tgt->getBearing();  //
  int16_t RelBearing = Look.getRelBearing(Tgt);
#ifdef CONS_OUTPUT
  if(CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 25))
  { Format_String(CONS_UART_Write, "Traffic: ");
    CONS_UART_Write('#');
    CONS_UART_Write('0'+WarnLevel);
    CONS_UART_Write(' ');
    // Format_Hex(CONS_UART_Write, Bearing);
    // CONS_UART_Write(' ');
    uint16_t DirIdx = (Bearing+0x800)>>12; DirIdx&=0x0F;
    Format_String(CONS_UART_Write, Dir[DirIdx]);
    CONS_UART_Write(' ');
    uint16_t RelDirIdx = (RelBearing+0x1000)>>13; RelDirIdx&=0x07;
    Format_String(CONS_UART_Write, RelDir[RelDirIdx]);
    CONS_UART_Write(' ');
    Format_UnsDec(CONS_UART_Write, (uint16_t)(HorDist/2));
    Format_String(CONS_UART_Write, "m ");
    Format_UnsDec(CONS_UART_Write, (uint16_t)(TimeMargin/2));
    Format_String(CONS_UART_Write, "s\n");
    xSemaphoreGive(CONS_Mutex); }
#endif
  // SoundMsg("Traffic");
}
#endif
#endif

// static uint16_t PrevBattVolt = 0;     // [mV]
static Delay<uint16_t, 32> BatteryVoltagePipe;
uint32_t BatteryVoltage = 0;          // [1/256 mV] low-pass filtered battery voltage
 int32_t BatteryVoltageRate = 0;      // [1/256 mV/sec] low-pass filtered battery voltage rise/drop rate

int8_t BattCapacity(uint16_t mVolt)        // deduce battery capacity from its voltage
{ if(mVolt>=4100) return 100;              // if 4.1V or more then full
  if(mVolt<=1000) return  -1;              // if below 1.0V then no-battery
  if(mVolt<=3300) return   0;              // if below 3.3V then empty
  return (mVolt-3300+4)>>3; }              // otherwise a linear function from 3.3V to 4.1V

int8_t BattCapacity(void) { return BattCapacity((BatteryVoltage+128)>>8); }

static char           Line[640];      // for printing out to the console, etc.

static LDPC_Decoder     Decoder;      // decoder and error corrector for the OGN Gallager/LDPC code

// FlightMonitor Flight;

// #define DEBUG_PRINT

// =======================================================================================================================================

#ifdef WITH_LOG

// log a received ADS-L packet
static int FlashLog(ADSL_RxPacket *RxPacket, uint32_t Time)
{ OGN_LogPacket<OGN_Packet> *LogPacket = FlashLog_FIFO.getWrite(); if(LogPacket==0) return -1; // allocate new packet in the LOG_FIFO
  memcpy(LogPacket->PktByte(), RxPacket->Packet.Byte, 20);
  LogPacket->Flags=0x80;                                                                       // set Rx flag
  LogPacket->Prot=1;          // this is an ADS-L, not OGN packet
  LogPacket->setTime(Time);
  LogPacket->setCheck();
  FlashLog_FIFO.Write();                                                                       // finalize the write
  return 1; }

// log a received OGN packet
static int FlashLog(OGN_RxPacket<OGN_Packet> *RxPacket, uint32_t Time)
{ OGN_LogPacket<OGN_Packet> *LogPacket = FlashLog_FIFO.getWrite(); if(LogPacket==0) return -1; // allocate new packet in the LOG_FIFO
  LogPacket->Packet = RxPacket->Packet;                                                          // copy the packet
  LogPacket->Flags=0x80;                                                                       // set Rx flag
  LogPacket->setTime(Time);
  LogPacket->setCheck();
  FlashLog_FIFO.Write();                                                                       // finalize the write
  return 1; }

// log own OGN packet
static int FlashLog(OGN_TxPacket<OGN_Packet> *Packet, uint32_t Time)
{ OGN_LogPacket<OGN_Packet> *LogPacket = FlashLog_FIFO.getWrite(); if(LogPacket==0) return -1;
  LogPacket->Packet = Packet->Packet;
  LogPacket->Flags=0x00;                                                                       // clear Rx flag
  // LogPacket->SNR = ;
  LogPacket->setTime(Time);
  LogPacket->setCheck();
  FlashLog_FIFO.Write();
  return 1; }

#endif // WITH_LOG

// ---------------------------------------------------------------------------------------------------------------------------------------

Relay_PrioQueue<OGN_RxPacket<OGN_Packet>, RelayQueueSize> OGN_RelayQueue;       // received OGN packets and candidates to be relayed
Relay_PrioQueue<ADSL_RxPacket, RelayQueueSize>           ADSL_RelayQueue;       // received ADSL packets and candidates to be relayed

#ifdef DEBUG_PRINT
static void PrintRelayQueue(uint8_t Idx)                    // for debug
{ uint8_t Len=0;
  // Len+=Format_String(Line+Len, "");
  if(!xSemaphoreTake(CONS_Mutex, 25) return;
  // Format_String(CONS_UART_Write, Line, Len);
  Line[Len++]='['; Len+=Format_Hex(Line+Len, Idx); Line[Len++]=']'; Line[Len++]=' ';
  Len+=OGN_RelayQueue.Print(Line+Len);
  Format_String(CONS_UART_Write, Line);
  xSemaphoreGive(CONS_Mutex); }
#endif

static bool GetRelayPacket(OGN_TxPacket<OGN_Packet> *Packet)      // prepare a packet to be relayed
{ if(OGN_RelayQueue.Sum==0) return 0;                     // if no packets in the relay queue
  XorShift32(Random.RX);                                  // produce a new random number
  uint8_t Idx=OGN_RelayQueue.getRand(Random.RX);          // get weight-random packet from the relay queue
  if(OGN_RelayQueue.Packet[Idx].Rank==0) return 0;        // should not happen ...
  memcpy(Packet->Packet.Byte(), OGN_RelayQueue[Idx]->Byte(), OGN_Packet::Bytes); // copy the packet
  Packet->Packet.Header.Relay=1;                          // increment the relay count (in fact we only do single relay)
  // Packet->Packet.calcAddrParity();
  if(!Packet->Packet.Header.Encrypted) Packet->Packet.Whiten(); // whiten but only for non-encrypted packets
  Packet->calcFEC();                                      // Calc. the FEC code => packet ready for transmission
  // PrintRelayQueue(Idx);  // for debug
  OGN_RelayQueue.decrRank(Idx);                           // reduce the rank of the packet selected for relay
  return 1; }

static bool GetRelayPacket(ADSL_Packet *Packet)           // prepare a packet to be relayed
{ if(ADSL_RelayQueue.Sum==0) return 0;                    // if no packets in the relay queue
  XorShift32(Random.RX);                                  // produce a new random number
  uint8_t Idx=ADSL_RelayQueue.getRand(Random.RX);         // get weight-random packet from the relay queue
  if(ADSL_RelayQueue.Packet[Idx].Rank==0) return 0;       // should not happen ...
  *Packet = ADSL_RelayQueue[Idx]->Packet;
  Packet->setRelay();
  Packet->Scramble();
  Packet->setCRC24();
  ADSL_RelayQueue.decrRank(Idx);                           // reduce the rank of the packet selected for relay
  return 1; }

static void CleanRelayQueue(uint32_t Time, uint32_t Delay=12) // remove "old" packets from the relay queue
{ Time-=Delay;
  uint8_t Sec = Time%60;
  OGN_RelayQueue.cleanTime(Sec);                         // remove packets 20(default) seconds into the past
  uint8_t qSec = Sec%15;
  ADSL_RelayQueue.cleanTime(qSec<<2); }

// ---------------------------------------------------------------------------------------------------------------------------------------

static uint16_t InfoParmIdx = 0;                // the round-robin index to info records in info packets

static int ReadInfo(OGN1_Packet &Packet)        // encode info elements in the OGN packet
{ Packet.clrInfo();
  uint8_t ParmIdx;
  for( ParmIdx=InfoParmIdx; ; )                 // loop over info elements
  { const char *Parm = Parameters.InfoParmValue(ParmIdx);
    if(Parm)                                    //
    { // printf("Parm[%d]=%s\n", ParmIdx, Parm);
      if(Parm[0])                               // if parameter is not empty
      { int Add=Packet.addInfo(Parm, ParmIdx);  // add this info element to the packet
        if(Add==0) break; }                     // if not enough space to add then end the loop
    }
    ParmIdx++; if(ParmIdx>=Parameters.InfoParmNum) ParmIdx=0; // wrap around the info list
    if(ParmIdx==InfoParmIdx) break;             // break when you get to where you started from
  }
  InfoParmIdx = ParmIdx;                        // remember where you stopped
  Packet.setInfoCheck();                        // 
  return Packet.Info.DataChars; }               // zero => no info parameters were stored

// ---------------------------------------------------------------------------------------------------------------------------------------

template <class Type>
 static uint8_t Limit(Type X, Type Low, Type Upp)
{ if(X<Low) return Low;
  if(X>Upp) return Upp;
  return X; }

#ifdef GPS_PinPPS
static bool getTelemSatPPS(ADSL_Packet &Packet)
{ Packet.Init(0x42);
  Packet.setAddress    (Parameters.Address);
  Packet.setAddrTypeOGN(Parameters.AddrType);
  Packet.setRelay(0);
  Packet.Telemetry.Header.TelemType=0x3;                            // 3 = GPS telemetry
  Packet.SatSNR.Header.GNSStype=1;                                  // 1 = GPS PPS monitor
  if(PPS_Intr_Count==0) return 0;
  uint32_t msTime = xTaskGetTickCount();                            // [ms] current sys-time
  uint32_t PPSage = msTime-PPS_Intr_msTime;                         // [ms] how old the last PPS is
  if(PPSage>20000) return 0;
  uint32_t UTC = GPS_TimeSync.UTC;
  uint32_t UTCage = msTime-GPS_TimeSync.sysTime;                    // [ms] time since last ref. UTC
  PPSage -= UTCage;                                                 //
  PPSage += 500;
  Packet.SatPPS.Data.UTC = UTC - PPSage/1000;                       // [sec] the UTC time of the last PPS interrupt
  Packet.SatPPS.Data.ClockTime = msTime-PPS_usPrecTime;             //
  Packet.SatPPS.Data.ClockTimeRMS = Limit(IntSqrt(PPS_usTimeRMS<<4), (uint32_t)0, (uint32_t)255);
  Packet.SatPPS.Data.RefClock = 16;                                 // [MHz]
  Packet.SatPPS.Data.PPScount = Limit(PPS_Intr_Count, (uint32_t)0, (uint32_t)240);      // [sec]
  int32_t FreqError = -PPS_usPeriodErr;
  FreqError = (FreqError+8)>>4;                                     // [ppm]
  Packet.SatPPS.Data.PPSerror = Limit(FreqError, (int32_t)-127, (int32_t)+127);
  Packet.SatPPS.Data.PPSresid = Limit(IntSqrt(PPS_usPeriodRMS<<4), (uint32_t)0, (uint32_t)255);
  return 1; }
#else
static bool getTelemSatPPS(ADSL_Packet &Packet) { return 0; }
#endif

static bool getTelemSatSNR(ADSL_Packet &Packet)
{ Packet.Init(0x42);
  Packet.setAddress(Parameters.Address);
  Packet.setAddrTypeOGN(Parameters.AddrType);
  Packet.setRelay(0);
  Packet.Telemetry.Header.TelemType=0x3;                            // 3 = GPS telemetry
  Packet.SatSNR.Header.GNSStype=0;                                  // 0 = GPS satellite SNR
  for(uint8_t Sys=0; Sys<5; Sys++)
  { Packet.SatSNR.Data.SatSNR[Sys]=GPS_SatMon.getSysStatus(Sys); }
  // Serial.printf("SatSNR: %04X %04X %04X %04X %04X\n",
  //     Packet.SatSNR.Data.SatSNR[0], Packet.SatSNR.Data.SatSNR[1], Packet.SatSNR.Data.SatSNR[2], Packet.SatSNR.Data.SatSNR[3], Packet.SatSNR.Data.SatSNR[4]);
  Packet.SatSNR.Data.Inbalance = 0;
  Packet.SatSNR.Data.PDOP = GPS_SatMon.PDOP;
  Packet.SatSNR.Data.HDOP = GPS_SatMon.HDOP;
  Packet.SatSNR.Data.VDOP = GPS_SatMon.VDOP;
  return GPS_SatMon.Size>0; }

static bool getTelemInfo(ADSL_Packet &Packet)
{ Packet.Init(0x42);
  Packet.setAddress    (Parameters.Address);
  Packet.setAddrTypeOGN(Parameters.AddrType);
  Packet.setRelay(0);
  static uint8_t InfoIdx=0;
  char *Value=0;
  for( ; ; )
  { InfoIdx++; if(InfoIdx>=Parameters.InfoParmNum) { InfoIdx=0; break; }
    Value=Parameters.InfoParmValue(InfoIdx);
    if(Value[0]) break; }
  if(Value==0 || Value[0]==0) return 0;
  Packet.Info.Header.TelemType=0x01;
  Packet.Info.Header.InfoType=InfoIdx;
  uint8_t Idx=0;
  for( ; Idx<14; Idx++)
  { char Ch=Value[Idx]; if(Ch==0) break;
    Packet.Info.Msg[Idx]=Ch; }
  for( ; Idx<14; Idx++)
  { Packet.Info.Msg[Idx]=0; }
  return 1; }

static bool getTelemStatus(ADSL_Packet &Packet, const GPS_Position *GPS)
{ Packet.Init(0x42);
  Packet.setAddress    (Parameters.Address);
  Packet.setAddrTypeOGN(Parameters.AddrType);
  Packet.setRelay(0);
  Packet.Telemetry.Header.TelemType=0x0;                            // 0 => device status
  if(GPS) GPS->EncodeTelemetry(Packet);
#ifdef WITH_NRF52
  if(Packet.Telemetry.Baro.Temperature==(-128)) Packet.Telemetry.Baro.Temperature = (readMCUtemperature()+2)/5;
#endif
#ifdef WITH_SX1276
  if(Packet.Telemetry.Baro.Temperature==(-128)) Packet.Telemetry.Baro.Temperature=Radio_ChipTemperature*2;
#endif
  uint8_t SNR = (GPS_SatSNR+2)/4;                                   // encode number of satellites and SNR in the Status packet
  if(SNR>10) { SNR-=10; if(SNR>31) SNR=31; }
        else { SNR=0; }
  Packet.Telemetry.GPS.SNR=SNR;
  uint16_t BattVolt = (BatteryVoltage+128)>>8;                      // [mV] measure battery voltage
  Packet.Telemetry.Battery.Voltage  = EncodeUR2V8(BattVolt/4);
  int BattCap = ((int)BattVolt-3300)/13;                            // approx. formula
  Packet.Telemetry.Battery.Capacity = Limit(BattCap, 0, 63);
  Packet.Telemetry.Radio.RxNoise = Limit(120+(int)floorf(Radio_BkgRSSI+0.5), 0, 63);
  Packet.Telemetry.Radio.RxRate  = EncodeUR2V4(floorf(Radio_PktRate*4+0.5f));
  Packet.Telemetry.Radio.TxPower = Limit(Parameters.TxPower-10, 0, 15);
  return 1; }

static bool getTelemetry(ADSL_Packet &Packet, const GPS_Position *GPS, uint8_t Type)
{ if(Type==0 || GhostSilent) return getTelemStatus(Packet, GPS);
  if(Type==1) return getTelemSatSNR(Packet);
  if(Type==2) return getTelemInfo  (Packet);
  if(Type==3) return getTelemSatPPS(Packet);
  return 0; }

static uint16_t ReadBattery(void)
{
// #ifdef WITH_ESP32
  uint16_t BattVolt = BatterySense();                                        // [mV] measure battery voltage
  if(BattVolt==0) return BattVolt;

  if(BatteryVoltage>0)
  { // int32_t PrevVolt = BatteryVoltage;
    int32_t Rate = ((uint32_t)BattVolt<<8) - BatteryVoltage;                 // [1/256 mV]
    BatteryVoltage += (Rate+32)>>6;                                          // [1/256 mV] low-pass battery voltage measurement
    uint16_t Volt = (BatteryVoltage+16)>>5;
    int16_t Diff = Volt-BatteryVoltagePipe.Input(Volt);
    BatteryVoltageRate = Diff; }
    // BatteryVoltageRate = BatteryVoltage - PrevVolt; }
    // int16_t BattVoltDiff = BattVolt - PrevBattVolt;
    // int32_t Diff = ((int32_t)BattVoltDiff<<8) - BatteryVoltageRate;
    // BatteryVoltageRate += Diff/256; }
    // BatteryVoltageRate = (((int32_t)BattVoltDiff<<8) + BatteryVoltageRate*255 + 128)>>8; }
  else
  { BatteryVoltage = BattVolt<<8;
    // PrevBattVolt = BattVolt;
    BatteryVoltagePipe.Clear(BattVolt<<3);
    BatteryVoltageRate = 0; }
  // PrevBattVolt = BattVolt;

#ifdef DEBUG_PRINT
  if(xSemaphoreTake(CONS_Mutex, 25))
  { Format_String(CONS_UART_Write, "Battery: ");
    // Format_UnsDec(CONS_UART_Write, BattVolt);
    // CONS_UART_Write(' ');
    // Format_UnsDec(CONS_UART_Write, PrevBattVolt);
    // CONS_UART_Write(' ');
    // Format_UnsDec(CONS_UART_Write, BatteryVoltage, 2);
    // CONS_UART_Write(' ');
    // Format_SignDec(CONS_UART_Write, BatteryVoltageRate, 2);
    // CONS_UART_Write(' ');
    Format_UnsDec(CONS_UART_Write, (10*BatteryVoltage+128)>>8, 5, 4);
    Format_String(CONS_UART_Write, "V ");
    Format_SignDec(CONS_UART_Write, (600*BatteryVoltageRate+128)>>8, 3, 1);
    Format_String(CONS_UART_Write, "mV/min\n");
    xSemaphoreGive(CONS_Mutex); }
#endif
// #endif
  return BattVolt; }

static void ReadStatus(OGN_Packet &Packet)
{
  // Packet.clrHumidity();
#ifdef WITH_STM32
#ifdef WITH_JACEK
  uint16_t MCU_Vbatt   = Measure_Vbatt();                                    // [0.001V]
  Packet.EncodeVoltage(((MCU_Vbatt<<3)+62)/125);                             // [1/64V]
  if(MCU_Vbatt<3600)
  { uint16_t FlashLen = 3600-MCU_Vbatt; if(FlashLen>250) FlashLen=250;
    LED_BAT_Flash(FlashLen); }
#else // WITH_JACEK
  uint16_t MCU_VCC   = Measure_MCU_VCC();                                    // [0.001V]
  Packet.EncodeVoltage(((MCU_VCC<<3)+62)/125);                               // [1/64V]
#endif
  int16_t MCU_Temp  = Measure_MCU_Temp();                                    // [0.1degC]
#endif

  // Packet.clrTemperature();

  ReadBattery();
  Packet.EncodeVoltage(((BatteryVoltage>>2)+500)/1000);            // [1/64V] encode into the status packet

// #ifdef WITH_SX1262
//   if(Packet.Status.Pressure==0) Packet.clrTemperature();
// #else
//   if(Packet.Status.Pressure==0) Packet.EncodeTemperature(Radio_ChipTemperature*10); // [0.1degC]
// #endif
  Packet.Status.RadioNoise = floorf(-2*Radio_BkgRSSI+0.f); // TRX.averRSSI;                         // [-0.5dBm] write radio noise to the status packet

  uint8_t TxPower = Parameters.TxPower-4;
  if(TxPower>15) TxPower=15;
  Packet.Status.TxPower = TxPower;

  uint16_t RxRate = floorf(Radio_PktRate*60+0.5f)+1;
  uint8_t RxRateLog2=0; RxRate>>=1; while(RxRate) { RxRate>>=1; RxRateLog2++; }
  Packet.Status.RxRate = RxRateLog2;

  if(Parameters.Verbose>0)
  { uint8_t Len=0;
    Len+=Format_String(Line+Len, "$POGNR,");                                  // NMEA report: radio status
    Len+=Format_UnsDec(Line+Len, (uint32_t)Radio_FreqPlan.Plan);              // which frequency plan
    Line[Len++]=',';
    Len+=Format_UnsDec(Line+Len, (uint32_t)roundf(Radio_PktRate*60));
    // Len+=Format_UnsDec(Line+Len, (uint32_t)RX_OGN_Count64);                   // number of OGN packets received
    Line[Len++]=',';
    Line[Len++]=',';
    Len+=Format_SignDec(Line+Len, (int32_t)roundf(Radio_BkgRSSI*10), 2, 1);       // average RF level (over all channels)
    // Len+=Format_SignDec(Line+Len, -5*TRX.averRSSI, 2, 1);                     // average RF level (over all channels)
    Line[Len++]=',';
    Len+=Format_SignDec(Line+Len, Radio_TxCredit/100, 2, 1);                       // [sec] transmitter on-air time counter
    Line[Len++]=',';
#ifdef WITH_SX1276
    Len+=Format_SignDec(Line+Len, (int32_t)Radio_ChipTemperature);
    // Len+=Format_SignDec(Line+Len, (int16_t)TRX.chipTemp);                     // the temperature of the RF chip
#endif
    Line[Len++]=',';
    // Len+=Format_SignDec(Line+Len, MCU_Temp, 2, 1);
    Line[Len++]=',';
#ifdef WITH_STM32
#ifdef WITH_JACEK
    Len+=Format_UnsDec(Line+Len, (MCU_Vbatt+5)/10, 3, 2);
#else
    // Len+=Format_UnsDec(Line+Len, (MCU_VCC+5)/10, 3, 2);
#endif
#endif

    Len+=NMEA_AppendCheckCRNL(Line, Len);                                    // append NMEA check-sum and CR+NL
    // LogLine(Line);
    // if(CONS_UART_Free()>=128)
#ifdef CONS_OUTPUT
    if(CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 25))
    { if(CONS_UART_Free()>Len) Format_String(CONS_UART_Write, Line, 0, Len);                          // send the NMEA out to the console
      xSemaphoreGive(CONS_Mutex); }
#endif
    SysLog_Line(Line, Len, 0, 25, 1);
  }
}

// static void ReadStatus(OGN_TxPacket<OGN_Packet> &StatPacket)
// { ReadStatus(StatPacket.Packet); }

#ifndef WITH_LOOKOUT                                    // with LookOut the PFLAU is produced inside LookOut
static uint8_t WritePFLAU(char *NMEA, uint8_t GPS=1)    // produce the (mostly dummy) PFLAU to satisfy XCsoar and LK8000
{ uint8_t Len=0;
  Len+=Format_String(NMEA+Len, "$PFLAU,");
  NMEA[Len++]='0';                                      // number of targets
  NMEA[Len++]=',';
  NMEA[Len++]='0'+GPS;                                  // TX status
  NMEA[Len++]=',';
  NMEA[Len++]='0'+GPS;                                  // GPS status
  NMEA[Len++]=',';
  NMEA[Len++]='1';                                      // power status: one could monitor the supply
  NMEA[Len++]=',';
  NMEA[Len++]='0';
  NMEA[Len++]=',';
  NMEA[Len++]=',';
  NMEA[Len++]='0';
  NMEA[Len++]=',';
  NMEA[Len++]=',';
  Len+=NMEA_AppendCheckCRNL(NMEA, Len);
  NMEA[Len]=0;
  return Len; }
#endif

// ---------------------------------------------------------------------------------------------------------------------------------------

#ifdef WITH_MESHT
static MeshtProto_NodeInfo Mesht_NodeInfo;
static MeshtProto_GPS Mesht_GPS;
static MeshtProto_GPS Mesht_RefGPS;
static AES128 AES;

static uint32_t MeshtHash(uint32_t X)
{ X ^= X>>16;
  X *= 0x85ebca6b;
  X ^= X>>13;
  X *= 0xc2b2ae35;
  X ^= X>>16;
  return X; }

static int getMeshNodeInfo(void)
{ Mesht_NodeInfo.Clear();
  Mesht_NodeInfo.MAC=getUniqueID();
  sprintf(Mesht_NodeInfo.ID,    "!%08lx",   (unsigned long)(uint32_t)Mesht_NodeInfo.MAC);
  sprintf(Mesht_NodeInfo.Short, "%04x",    (uint16_t)Mesht_NodeInfo.MAC);
  Mesht_NodeInfo.Role=5;                 // 5:tracker
#if defined(WITH_TBEAM07) || defined(WITH_TBEAM10) || defined(WITH_TBEAM12)
  Mesht_NodeInfo.Hardware=4;             // 4:T-Beam
#endif
#ifdef WITH_HTIT_TRACKER
  Mesht_NodeInfo.Hardware=48;            // ?
#endif
  sprintf(Mesht_NodeInfo.Name, "OGN:%X:%s:%s", Parameters.AcftType, Parameters.Reg, Parameters.Pilot);
  return 1; }

static int getMeshtGPS(const GPS_Position *Position)
{ Mesht_GPS.Clear();
  Mesht_GPS.Time = Position->getUnixTime();
  if(!Position->isValid()) return 0;
  Mesht_GPS.Lat = (int64_t)Position->Latitude*50/3;
  Mesht_GPS.Lon = (int64_t)Position->Longitude*50/3;
  Mesht_GPS.AltMSL = (Position->Altitude+5)/10; Mesht_GPS.hasAltMSL=Mesht_GPS.AltMSL>0;
  Mesht_GPS.Speed  = (Position->Speed+5)/10; Mesht_GPS.hasSpeed=1;
  Mesht_GPS.Track  =  Position->Heading*10; Mesht_GPS.hasTrack=1;
  Mesht_GPS.Prec_bits=32;
  return 1; }

static int getMeshtPacket(MESHT_Packet *Packet, const GPS_Position *Position)
{ if(Parameters.GhostMode) return 0;
  int OK=Packet->setHeader(Parameters.Address, Parameters.AddrType, Parameters.AcftType, getUniqueID(), 5);
  if(!OK) return 0;
  static uint8_t InfoBackOff=0;
  int Len=0;
  OK=getMeshtGPS(Position);
  if(OK) Len=MeshtProto::EncodeGPS(Packet->getMeshtMsg(), Mesht_GPS);
  bool Pos=OK;
  if(!OK || InfoBackOff==0)
  { OK=getMeshNodeInfo();
    if(OK) Len=MeshtProto::EncodeNodeInfo(Packet->getMeshtMsg(), Mesht_NodeInfo);
    InfoBackOff = 7+Random.RX%5;
    Pos=0; }
  if(!OK || Len==0) return 0;
  if(Pos)
  { if(!Mesht_GPS.TimeDistLimit(Mesht_RefGPS)) return 0;
    if(InfoBackOff) InfoBackOff--;
    Mesht_RefGPS=Mesht_GPS; }
  Packet->Len=Packet->HeaderSize+Len;
  Packet->Header.PktID ^= MeshtHash(Packet->Header.Src+Mesht_GPS.Time);  // scramble packet-ID by the hash of MAC and Time
  OK=Packet->encryptMeshtMsg(AES);
  return OK; }
#endif

// ---------------------------------------------------------------------------------------------------------------------------------------

uint32_t RxProc_Count[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };

static const int32_t MaxRxDist = 25000;  // [m] assumed maximum reception distance, what is more is asusmed be badly decoded and dropped

// process received OGN packets
static void ProcessRxOGN(OGN_RxPacket<OGN_Packet> *RxPacket, uint8_t RxPacketIdx, uint32_t RxTime, bool doRelay)
{ uint32_t Address  = RxPacket->Packet.Header.Address;                               // address
  uint8_t  AddrType = RxPacket->Packet.Header.AddrType;                              // address-type: FLR/OGN convention
  bool OwnPacket = Address==Parameters.Address;                                      // same address may arrive with another protocol's type
  RxPacket->LatDist=0;
  RxPacket->LonDist=0;
  RxPacket->AltDist=0;
  if(RxPacket->Packet.Header.NonPos)                                                 // status or info packet
  { if(!OwnPacket && RxPacket->Packet.isStatus())
      GhostAltitudeObserve(RxPacket->Packet.DecodeAltitude(), RxPacket->Packet.Status.FixQuality>0,
                           RxTime, GPS_Altitude/10);
    if(RxPacket->Packet.isInfo())                                                    // info packet
    { char Call[16]= { 0 };
      if(RxPacket->RxErr<=8 && RxPacket->Packet.getInfo(Call, 5)>0)
      { // Serial.printf("ProcessRxOGN() %02X:%06X Call=%s %de\n", AddrType, Address, Call, RxPacket->RxErr);
#ifdef WITH_LOOKOUT
        Look.setTargetCall(Address, Call);
#endif
      }
    }
#ifdef WITH_SDLOG
    IGClog_OGN_FIFO.Write(*RxPacket);                                                     // log all non-position packets ?
#endif
    return ; }
  if(OwnPacket) return;                                                             // don't process my own (relayed) packets
  if(!RxPacket->Packet.Header.Encrypted)
    GhostAltitudeObserve(RxPacket->Packet.DecodeAltitude(), true, RxTime, GPS_Altitude/10);
  if(RxPacket->Packet.Header.Encrypted && RxPacket->RxErr<10)                         // here we attempt to relay encrypted packets
  { RxPacket->calcRelayRank();
    if(!doRelay) RxPacket->Rank=0;
    OGN_RxPacket<OGN_Packet> *PrevRxPacket = OGN_RelayQueue.addNew(RxPacketIdx);      // add to the relay queue and get the previous packet of same ID
#ifdef WITH_SDLOG
    IGClog_OGN_FIFO.Write(*RxPacket);                                                 // log encrypted position packets
#endif
    return; }
  int32_t LatDist=0, LonDist=0; uint8_t Warn=0;
  bool DistOK = RxPacket->Packet.calcDistanceVector(LatDist, LonDist, GPS_Latitude, GPS_Longitude, GPS_LatCosine, MaxRxDist)>=0;
  if(DistOK)                                                                          // reasonable reception distance
  { RxPacket->LatDist=LatDist;
    RxPacket->LonDist=LonDist;
    RxPacket->AltDist=(int32_t)RxPacket->Packet.DecodeAltitude()-GPS_Altitude/10;     // [m] target altitude relative to receiver
    RxPacket->calcRelayRank();                                                       // calculate the relay-rank (priority for relay)
    if(!doRelay) RxPacket->Rank=0;
    OGN_RxPacket<OGN_Packet> *PrevRxPacket = OGN_RelayQueue.addNew(RxPacketIdx);          // add to the relay queue and get the previous packet of same ID
    // Serial.printf("ProcessRxOGN : %02X:%06X [%+5d,%+5d]m\n",
    //          RxPacket->Packet.Header.AddrType, RxPacket->Packet.Header.Address, LatDist, LonDist);
#ifdef WITH_POGNT
    { uint8_t Len=RxPacket->WritePOGNT(Line);                                         // print on the console as $POGNT
#ifdef CONS_OUTPUT
      if(Parameters.Verbose>0)
      if(CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 25))
      { Format_String(CONS_UART_Write, Line, 0, Len);
        xSemaphoreGive(CONS_Mutex); }
#endif
      SysLog_Line(Line, Len, 0, 25, 1);
    }
#endif
//     Len=RxPacket->Packet.WriteAPRS(Line, RxTime);                                     // print on the console as APRS message
//     xSemaphoreTake(CONS_Mutex, 25);
//     Format_String(CONS_UART_Write, Line, 0, Len);
//     xSemaphoreGive(CONS_Mutex);

#ifdef WITH_LOOKOUT
    const LookOut_Target *Tgt=Look.ProcessTarget(RxPacket->Packet, RxTime, RxPacket->RxProt, RxPacket->RxRSSI); // process the received target postion
    if(Tgt) Warn=Tgt->WarnLevel;                                                      // remember warning level of this target
    RxPacket->Warn = Warn>0;
#ifdef WITH_GDL90
    if(Tgt)
    { Look.Write(GDL_REPORT, Tgt);                                                    // produce GDL90 report for this target
      if(xSemaphoreTake(CONS_Mutex, 25))
      { GDL_REPORT.Send(CONS_UART_Write, 20);                                         // transmit as traffic position report (not own-ship)
        xSemaphoreGive(CONS_Mutex); } }
#endif
#ifdef WITH_BEEPER
    // if(AlarmThresh==0) Play(Play_Vol_1 | Play_Oct_2 | (7+2*Warn), 3+16*Warn);
#endif
#else // if not WITH_LOOKOUT
#ifdef WITH_BEEPER
    // if(AlarmThresh==0) Play(Play_Vol_1 | Play_Oct_2 | 7, 3);                         // if Knob>12 => make a beep for every received packet
#endif
#endif // WITH_LOOKOUT

    RxPacket->Packet.Header.Relay=1;                                                  // keep local relay marking for forwarding
#if defined(WITH_MOBILE) && defined(WITH_WIFI)
    MOBILE_SendOGN(RxPacket->Packet);                                                // send received OGN packet to the mobile network
#endif

     bool Signif = Warn || PrevRxPacket==0;
     if(!Signif) Signif=OGN_isSignif(&(RxPacket->Packet), &(PrevRxPacket->Packet));  // compare against previous packet of same ID from the relay queue
#ifdef WITH_APRS
     if(Signif) APRSrx_FIFO.Write(*RxPacket);                                        // APRS queue for received packets
#endif
#ifdef WITH_LOG
     if((Signif && Flight.inFlight()) || Warn) FlashLog(RxPacket, RxTime);                                          // log only significant packets
#endif
#ifdef WITH_SDLOG
     if(Signif || Warn) IGClog_OGN_FIFO.Write(*RxPacket);
#endif
#ifdef WITH_PFLAA
    { uint8_t Len=0;
#ifdef WITH_LOOKOUT
      if(Tgt) { Len=Tgt->WritePFLAA(Line); }
      else
#endif
      { Len=RxPacket->WritePFLAA(Line, Warn, LatDist, LonDist, RxPacket->Packet.DecodeAltitude()-GPS_Altitude/10); }
#ifdef WITH_BLE_SPP
      if(Len>0 && xSemaphoreTake(BLE_Mutex, 25))
      { if(BLE_UART_Free()>Len) Format_String(BLE_UART_Write, Line, 0, Len);
        xSemaphoreGive(BLE_Mutex); }
#endif
#ifdef CONS_OUTPUT
      if(Parameters.Verbose>0 && Len>0 && CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 25))
      { if(CONS_UART_Free()>Len) Format_String(CONS_UART_Write, Line, 0, Len);
        xSemaphoreGive(CONS_Mutex); }
#endif
      if(Len>0) SysLog_Line(Line, Len, 0, 25, 1);
    }
#endif // WITH_PFLAA
/*
#ifdef WITH_PFLAA
    if( (Parameters.Verbose>0)   // print PFLAA on the console for the received packet
#ifdef WITH_LOOKOUT
    && (!Tgt)
#endif
    )
    { uint8_t Len=RxPacket->WritePFLAA(Line, Warn, LatDist, LonDist, RxPacket->Packet.DecodeAltitude()-GPS_Altitude/10);
      xSemaphoreTake(CONS_Mutex, 25);
      Format_String(CONS_UART_Write, Line, 0, Len);
      xSemaphoreGive(CONS_Mutex);
#ifdef WITH_SDLOG
      if(Log_Free()>=128)
      { xSemaphoreTake(Log_Mutex, 25);
        Format_String(Log_Write, Line, 0, Len);                                // send the NMEA out to the log file
        xSemaphoreGive(Log_Mutex); }
#endif
    }
#endif // WITH_PFLAA
*/
#ifdef WITH_MAVLINK
   MAV_ADSB_VEHICLE MAV_RxReport;
   RxPacket->Packet.Encode(&MAV_RxReport);
   MAV_RxMsg::Send(sizeof(MAV_RxReport), MAV_Seq++, MAV_SysID, MAV_COMP_ID_ADSB, MAV_ID_ADSB_VEHICLE, (const uint8_t *)&MAV_RxReport, GPS_UART_Write);
   // xSemaphoreTake(CONS_Mutex, 25);
   // MAV_RxMsg::Send(sizeof(MAV_RxReport), MAV_Seq++, MAV_SysID, MAV_COMP_ID_ADSB, MAV_ID_ADSB_VEHICLE, (const uint8_t *)&MAV_RxReport, CONS_UART_Write);
   // xSemaphoreGive(CONS_Mutex);
#endif
  }
}

static bool ADSL_isSignif(const ADSL_Packet *Packet, const ADSL_Packet *PrevPacket)
{ if(PrevPacket==0) return 1;
  int8_t TimeDelta = Packet->TimeStamp - PrevPacket->TimeStamp;            // [0.25sec]
  if(TimeDelta<0) TimeDelta+=60;                                           // [0.25sec] time since previous  packet
  if(TimeDelta>=20) return 1;                                              // [0.25sec] if more than 5sec time diff. then return  "yes"
  int16_t Climb = Packet->getClimb();                                      // [0.125m/s]
  if(abs(Climb)>=80) return 1;                                             // if climb/decent rate more than 10m/s
  if(Packet->hasAlt() && PrevPacket->hasAlt())
  { int32_t AltDelta=Packet->getAlt()-PrevPacket->getAlt();                // [m] altitude change
    if(abs(AltDelta)>=20)  return 1; }                                     // if more than 20m altitude change
  int16_t PrevClimb = PrevPacket->getClimb();                              // [0.125m/s]
  int32_t DistDeltaV = (int32_t)(Climb-PrevClimb)*TimeDelta;               // [0.125/4m]
  if(abs(DistDeltaV)>=640) return 1;                                       // if climb distance >= 20m
  int16_t Speed = Packet->getSpeed();                                      // [0.25m/s]
  int16_t PrevSpeed = PrevPacket->getSpeed();                              // [0.25m/s]
  int32_t DistDeltaH = (int32_t)(Speed-PrevSpeed)*TimeDelta;               // [0.25/4m] speed change * time since last recorded packet
  if(abs(DistDeltaH)>=320) return 1;                                       // if extrapolation error more than 50m
  /// calc. turnrate and stuff ?
  return 0; }

// process received ADS-L packets
static void ProcessRxADSL(ADSL_RxPacket *RxPacket, uint8_t RxPacketIdx, uint32_t RxTime, bool doRelay)
{ uint32_t Address = RxPacket->Packet.getAddress();                                      // address
  uint8_t AddrType = RxPacket->Packet.getAddrTable();                                    // address-type: ADS-L convention
  uint8_t AddrTypeOGN = AddrType-4;
  if(AddrType<4) AddrTypeOGN=0;
  bool OwnPacket = Address==Parameters.Address                                           // is it my own aircraft ?
                && AddrTypeOGN==Parameters.AddrType;
  RxPacket->LatDist=0;
  RxPacket->LonDist=0;
  RxPacket->AltDist=0;
  if(RxPacket->Packet.isTelemetry())
  { // Serial.printf("ProcessRxADSL() %02X:%06X Telem:%d\n", AddrType, Address, RxPacket->Packet.Telemetry.Header.TelemType);
    char Call[16] = { 0 };
    if(RxPacket->RxErr<=4 && RxPacket->Packet.getInfo(Call, 5)>0)
    { // Serial.printf("ProcessRxADSL() %02X:%06X Call=%s %de\n", AddrType, Address, Call, RxPacket->RxErr);
#ifdef WITH_LOOKOUT
      Look.setTargetCall(Address, Call);
#endif
    }
#ifdef WITH_SDLOG
    IGClog_ADSL_FIFO.Write(*RxPacket);                                                     // log all telemetry packets$
#endif
    return ; }
  if(!RxPacket->Packet.isPosition()) return;
  if(OwnPacket) return;                                                             // don't process my own (relayed) packets
  if(RxPacket->Packet.hasAlt())
    GhostAltitudeObserve(RxPacket->Packet.getAlt(), true, RxTime,
                         (GPS_Altitude+GPS_GeoidSepar)/10);
  int32_t LatDist=0, LonDist=0; uint8_t Warn=0;
  bool DistOK = RxPacket->calcDistanceVector(LatDist, LonDist, GPS_Latitude, GPS_Longitude, GPS_LatCosine, MaxRxDist)>=0;
  if(DistOK)                                                                          // reasonable reception distance
  { RxPacket->LatDist=LatDist;
    RxPacket->LonDist=LonDist;
    RxPacket->AltDist=(int32_t)RxPacket->Packet.getAlt()-(GPS_Altitude+GPS_GeoidSepar)/10; // [m] target altitude relative to receiver
    RxPacket->calcRelayRank();                                                       // calculate the relay-rank (priority for relay)
    if(!doRelay) RxPacket->Rank=0;
    ADSL_RxPacket *PrevRxPacket = ADSL_RelayQueue.addNew(RxPacketIdx);   // add to the relay queue and get the previ>
    // Serial.printf("ProcessRxADSL: %02X:%06X [%+5d,%+5d]m\n",
    //          RxPacket->Packet.getAddrTable(), RxPacket->Packet.getAddress(), LatDist, LonDist);
#ifdef WITH_LOOKOUT
    const LookOut_Target *Tgt=Look.ProcessTarget(RxPacket->Packet, RxTime, RxPacket->RxProt, RxPacket->RxRSSI); // process the received target postion
    if(Tgt) Warn=Tgt->WarnLevel;                                                      // remember warning level of this target
    RxPacket->Warn = Warn>0;
#ifdef WITH_GDL90
    if(Tgt)
    { Look.Write(GDL_REPORT, Tgt);                                                    // produce GDL90 report for this target
      xSemaphoreTake(CONS_Mutex, 25);
      GDL_REPORT.Send(CONS_UART_Write, 20);                                           // transmit as traffic position report (not own-ship)
      xSemaphoreGive(CONS_Mutex); }
#endif
#ifdef WITH_BEEPER
    // if(AlarmThresh==0) Play(Play_Vol_1 | Play_Oct_2 | (7+2*Warn), 3+16*Warn);
#endif
#else // if not WITH_LOOKOUT
#ifdef WITH_BEEPER
    // if(AlarmThresh==0) Play(Play_Vol_1 | Play_Oct_2 | 7, 3);                            // if Knob>12 => make a beep for every received packet
#endif
#endif // WITH_LOOKOUT

    RxPacket->Packet.setRelay(1);                                                     // keep local relay marking for forwarding
#if defined(WITH_MOBILE) && defined(WITH_WIFI)
    MOBILE_SendADSL(RxPacket->Packet);                                               // send received ADS-L packet to the mobile network
#endif

    bool Signif = Warn || PrevRxPacket==0;
    if(!Signif) Signif=ADSL_isSignif(&(RxPacket->Packet), &(PrevRxPacket->Packet));  // compare against previous packet of same ID fr>
#ifdef WITH_LOG
    if((Signif && Flight.inFlight()) || Warn) FlashLog(RxPacket, RxTime);                                      // log only significant packets
#endif
#ifdef WITH_SDLOG
    if(Signif || Warn) IGClog_ADSL_FIFO.Write(*RxPacket);
#endif
#ifdef WITH_PFLAA
    { uint8_t Len=0;
#ifdef WITH_LOOKOUT
      if(Tgt) { Len=Tgt->WritePFLAA(Line); }
      else
#endif
      { Len=RxPacket->Packet.WritePFLAA(Line, Warn, LatDist, LonDist, RxPacket->Packet.getAlt()-(GPS_Altitude+GPS_GeoidSepar)/10); }
#ifdef WITH_BLE_SPP
      if(Len>0 && xSemaphoreTake(BLE_Mutex, 25))
      { if(BLE_UART_Free()>Len) Format_String(BLE_UART_Write, Line, 0, Len);
        xSemaphoreGive(BLE_Mutex); }
#endif
#ifdef CONS_OUTPUT
      if(Parameters.Verbose>0 && Len>0 && CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 25))
      { if(CONS_UART_Free()>Len) Format_String(CONS_UART_Write, Line, 0, Len);
        xSemaphoreGive(CONS_Mutex); }
#endif
      if(Len>0) SysLog_Line(Line, Len, 0, 25, 1);
    }
#endif // WITH_PFLAA
/*
#ifdef WITH_PFLAA
    if( Parameters.Verbose>0   // print PFLAA on the console for received packets
#ifdef WITH_LOOKOUT
    && (!Tgt)
#endif
    )
    { uint8_t Len=RxPacket->WritePFLAA(Line, Warn, LatDist, LonDist, RxPacket->Packet.DecodeAltitude()-GPS_Altitude/10);
      xSemaphoreTake(CONS_Mutex, 25);
      Format_String(CONS_UART_Write, Line, 0, Len);
      xSemaphoreGive(CONS_Mutex);
    }
#endif
*/
  }
}

static void DecodeRxOGN(FSK_RxPacket *RxPkt)
{ uint8_t RxPacketIdx  = OGN_RelayQueue.getNew();                   // get place for this new packet
  OGN_RxPacket<OGN_Packet> *RxPacket = OGN_RelayQueue[RxPacketIdx];
  uint8_t Check = RxPkt->Decode(*RxPacket, Decoder);
#ifdef DEBUG_PRINT
  Serial.printf("DecodeRxOGN : #%d [%d] %02X:%06X Err:%d Corr:%d Check:%d [%d]\n",
     RxPkt->Channel, RxPkt->Bytes, RxPacket->Packet.Header.AddrType, RxPacket->Packet.Header.Address,
     RxPkt->ErrCount(), RxPacket->RxErr, Check, RxPacketIdx);
#endif
  if(Check!=0 || RxPacket->RxErr>=15) return;                     // what limit on number of detected bit errors ?
  RxProc_Count[Radio_SysID_OGN]++;                                // count processed packets
  RxPacket->Packet.Dewhiten();
  RxPacket->RxProt=LookRxProt_OGN;
  ProcessRxOGN(RxPacket, RxPacketIdx, RxPkt->Time, 1); }

static void DecodeRxADSL(FSK_RxPacket *RxPkt, uint8_t RxProt=LookRxProt_MDR)
{ uint8_t RxPacketIdx  = ADSL_RelayQueue.getNew();                   // get place for this new packet
  ADSL_RxPacket *RxPacket = ADSL_RelayQueue[RxPacketIdx];
  int CorrErr=RxPkt->ErrCount();
  if(RxPkt->Manchester) CorrErr=ADSL_Packet::Correct(RxPkt->Data, RxPkt->Err);
#ifdef DEBUG_PRINT
  Serial.printf("DecodeRxADSL: #%d [%d] Err:%d Corr:%d [%d]\n",
          RxPkt->Channel, RxPkt->Bytes, RxPkt->ErrCount(), CorrErr, RxPacketIdx);
#endif
  if(CorrErr<0) return;
  RxProc_Count[RxPkt->SysID]++;
  memcpy(&(RxPacket->Packet.Version), RxPkt->Data, RxPacket->Packet.TxBytes-3);
  RxPacket->RxErr   = CorrErr;
  RxPacket->RxChan  = RxPkt->Channel;
  RxPacket->RxRSSI  = RxPkt->RSSI;
  RxPacket->RxProt  = RxProt;
  RxPacket->Correct = 1;
  RxPacket->Packet.Descramble();
  RxPacket->Packet.setEncrKey(3);
  // Serial.printf("DecodeRxADSL : #%d %02X:%06X Err:%d Corr:%d\n",
  //          RxPkt->Channel, RxPacket->Packet.getAddrTable(), RxPacket->Packet.getAddress(), RxPkt->ErrCount(), CorrErr);
  ProcessRxADSL(RxPacket, RxPacketIdx, RxPkt->Time, 1); }

static void DecodeRxLDR(FSK_RxPacket *RxPkt)
{ if(RxPkt->Bytes!=25 || RxPkt->Manchester) return;
  uint32_t CRC24 = ADSL_Packet::checkCRC24(RxPkt->Data, 24);
  uint8_t CRC8 = PAW_Packet::CRC8(RxPkt->Data, 25);
  uint8_t CorrErr=0;
  if(CRC24!=0x000000 && CRC8==0x00)
  { uint8_t ErrBit=ADSL_Packet::FindCRC24syndrome(CRC24);
    if(ErrBit!=0xFF)
    { ADSL_Packet::FlipBit(RxPkt->Data, ErrBit);
      ADSL_Packet::FlipBit(RxPkt->Err , ErrBit);
      CRC24=0x000000; CorrErr=1;
      CRC8 = PAW_Packet::CRC8(RxPkt->Data, 25); }
  }
  // Serial.printf("DecodeRxLDR() CRC:%06X:%02X %de\n", CRC24, CRC8, CorrErr);
  if(CRC8!=0x00) return;
  if(CRC24==0x000000)
  { // Serial.printf("LDR: %02ds+%dms #%d %+4.1fdBm %de\n",
    //          (RxPkt->Time)%60, RxPkt->msTime, RxPkt->Channel, -0.5*RxPkt->RSSI, RxPkt->ErrCount());
    // RxPkt->Bytes--;
    DecodeRxADSL(RxPkt, LookRxProt_LDR);
    return; }
  RxProc_Count[Radio_SysID_LDR]++;
  PAW_Packet::Whiten(RxPkt->Data, 24);                   // de-whiten the PAW packet
  if(PAW_Packet::IntCRC(RxPkt->Data, 24)!=0x00) return;  // internal XOR-CRC must be zero
  // Serial.printf("LDR: good PAW\n");
  PAW_Packet *PAW = (PAW_Packet *)RxPkt->Data;
  if(!PAW->isPos()) return;
  uint8_t RxPacketIdx  = OGN_RelayQueue.getNew();
  OGN_RxPacket<OGN_Packet> *RxPacket = OGN_RelayQueue[RxPacketIdx];
  if(PAW->Write(RxPacket->Packet)<=0) return;
#ifdef WITH_LOOKOUT
  const LookOut_Target *Tgt=Look.findTargetByAddress(PAW->Address);
  if(Tgt && (Tgt->AddrType<=4 || Tgt->AddrTypeRank>=128))                      // use random or explicitly observed address-type
  { uint8_t TargetAddrType=Tgt->AddrType;
    if(TargetAddrType<=4) RxPacket->Packet.Header.AddrType=0;                         // ADS-L random-ID tables => OGN random-ID
    else if(TargetAddrType<=7) RxPacket->Packet.Header.AddrType=TargetAddrType-4;     // ADS-L ICAO/FLARM/OGN => OGN type
    else TargetAddrType=0xFF;                                                         // OGN cannot represent extended ADS-L tables
    if(TargetAddrType!=0xFF) RxPacket->Packet.calcAddrParity();                       // type changed: restore header parity
  }
#endif
  RxPacket->Packet.Position.Time = RxPkt->Time%60;
  RxPacket->RxErr  = 0;
  RxPacket->RxChan = RxPkt->Channel;
  RxPacket->RxRSSI = RxPkt->RSSI;
  RxPacket->Correct = 1;
  RxPacket->RxProt = LookRxProt_PAW;
  ProcessRxOGN(RxPacket, RxPacketIdx, RxPkt->Time, !PAW->isUplink()); }

static void DecodeRxHDR(FSK_RxPacket *RxPkt)
{ if(RxPkt->Bytes!=24 || RxPkt->Manchester) return;
  uint32_t CRC24 = ADSL_Packet::checkCRC24(RxPkt->Data, 24);
  if(CRC24!=0)
  { uint8_t ErrBit=ADSL_Packet::FindCRC24syndrome(CRC24);
    if(ErrBit!=0xFF)
    { ADSL_Packet::FlipBit(RxPkt->Data, ErrBit);
      ADSL_Packet::FlipBit(RxPkt->Err , ErrBit);
      CRC24^=ADSL_Packet::CRC24syndrome(ErrBit); }
  }
  if(CRC24==0x000000)
  { // Serial.printf("HDR: %02ds+%dms #%d %+4.1fdBm %de\n",
    //          (RxPkt->Time)%60, RxPkt->msTime, RxPkt->Channel, -0.5*RxPkt->RSSI, RxPkt->ErrCount());
    DecodeRxADSL(RxPkt, LookRxProt_HDR); }
  // else Serial.printf("HDR: %02ds+%dms #%d %+4.1fdBm %de !%06X!\n",
  //            (RxPkt->Time)%60, RxPkt->msTime, RxPkt->Channel, -0.5*RxPkt->RSSI, RxPkt->ErrCount(), CRC);
}

static int FLR2ADSL(ADSL_Packet &ADSL, Flarm_Packet &FLR, int32_t RefLat, int32_t RefLon)
{ if(FLR.FAMP.MsgType!=2) return 0;
  FLR.FAMP.Decrypt(FLR.Nonce, FLR.Time);     // decrypt FAMP packet based on the Time
  ADSL.Init();
  ADSL.setAddrTable(FLR.FAMP.AddrType+4);    // address-type
  ADSL.setAddress(FLR.FAMP.Address);         // address
  ADSL.setAcftTypeOGN(FLR.FAMP.AcftType);    // [aircraft-type]
  int8_t qSec=0;
  uint32_t PosTime=FLR.FAMP.getPosTime(qSec, FLR.Time);  // here we could check if PosTime==FLR.Time
  if(qSec!=0 || (PosTime!=FLR.Time && PosTime!=FLR.Time+1)) return 0;
  ADSL.TimeStamp=((PosTime%15)<<2)+qSec;        // [1/4 sec]
  ADSL.setAlt(FLR.FAMP.getAltitude());          // [m] HAE
  int32_t Lat = FLR.FAMP.getLatitude(RefLat);
  int32_t Lon = FLR.FAMP.getLongitude(RefLon, Lat);
  ADSL.setLatUBX(Lat);                            // [FNT] <= [UBX]
  ADSL.setLonUBX(Lon);                            // [FNT] <= [UBX]
  ADSL.setClimb((FLR.FAMP.getClimb()*4+2)/5);     // [0.125 m/s] <= [0.1 m/s]
  ADSL.setSpeed((FLR.FAMP.getSpeed()*2+2)/5);     // [0.250 m/s] <= [0.1 m/s]
  ADSL.setTrack((FLR.FAMP.Track*0x20+20)/45);     // [9-bit cordic] <= [0.5 deg]
  ADSL.SourceIntegrity = FLR.FAMP.SIL;
  ADSL.DesignAssurance = FLR.FAMP.SDA;
  ADSL.NavigIntegrity  = FLR.FAMP.NIC+1;
  // ADSL.HorizAccuracy FLR.FAMP.getHorPrec();  // those are coded
  // ADSL.VertAccuracy FLR.FAMP.getVerPrec();
  // ADSL.VelAccuracy FLR.FAMP.getVelPrec();
  return 1; }

static void DecodeRxFLR(FSK_RxPacket *RxPkt)
{ uint8_t RxPacketIdx  = ADSL_RelayQueue.getNew();                   // get place for this new packet
  ADSL_RxPacket *RxPacket = ADSL_RelayQueue[RxPacketIdx];
  int CorrBits=Flarm_Packet::Correct(RxPkt->Data, RxPkt->Err, 4);
  uint16_t CRC=Flarm_Packet::checkCRC(RxPkt->Data, Flarm_Packet::Bytes);
  if(CorrBits<0 || CRC!=0x0000) return;
  RxProc_Count[Radio_SysID_FLR]++;
  Flarm_Packet *FLR = (Flarm_Packet *)RxPkt->Data;
  FLR->Time = RxPkt->Time;
  if(GPS_TimeSinceLock<=10) return;
  if(FLR2ADSL(RxPacket->Packet, *FLR, GPS_Latitude/3*50, GPS_Longitude/3*50 )==0) return;
  RxPacket->RxErr  = CorrBits;
  RxPacket->RxChan = RxPkt->Channel;
  RxPacket->RxRSSI = RxPkt->RSSI;
  RxPacket->RxProt = LookRxProt_FLR;
  RxPacket->Correct = 1;
  ProcessRxADSL(RxPacket, RxPacketIdx, FLR->Time, !FLR->FAMP.NoTrack); }

static void DecodeRxPacket(FSK_RxPacket *RxPkt)
{
#ifdef WITH_SDLOG
  { int Len=sprintf(Line, ">%u:%4d [%d:%d] #%d %+4.1fdBm ",                // dump received packet to the SD log
          RxPkt->Time, RxPkt->msTime, RxPkt->SysID, RxPkt->Bytes, RxPkt->Channel, -0.5*RxPkt->RSSI);
    for(uint8_t Idx=0; Idx<RxPkt->Bytes; Idx++)
    { Len+=Format_Hex(Line+Len, RxPkt->Data[Idx]); }
    Line[Len++]='\n'; Line[Len]=0;
    SysLog_Line(Line, Len, 0, 25, 1); }
#endif
  if(RxPkt->SysID==Radio_SysID_OGN ) return DecodeRxOGN (RxPkt);
  if(RxPkt->SysID==Radio_SysID_ADSL) return DecodeRxADSL(RxPkt);
  if(RxPkt->SysID==Radio_SysID_LDR ) return DecodeRxLDR (RxPkt);
  if(RxPkt->SysID==Radio_SysID_HDR ) return DecodeRxHDR (RxPkt);
  if(RxPkt->SysID==Radio_SysID_FLR ) return DecodeRxFLR (RxPkt);
/*
  { int CorrBits=Flarm_Packet::Correct(RxPkt->Data, RxPkt->Err, 4);
    uint16_t CRC=Flarm_Packet::checkCRC(RxPkt->Data, Flarm_Packet::Bytes);
    if(CorrBits>=0 && CRC==0x0000)
    { Flarm_Packet *FLR = (Flarm_Packet *)RxPkt->Data;
      FLR->Time = RxPkt->Time;
      // if(FLR2ADSL( , *FLR)) 
      // int Len=sprintf(Line, "$PXFLM,");
      // for(uint8_t Idx=0; Idx<Flarm_Packet::Bytes; Idx++)
      //   Len+=sprintf(Line+Len, "%02X", RxPkt->Data[Idx]);
      // Len+=NMEA_AppendCheckCRNL(Line, Len); Line[Len]=0;
      // if(xSemaphoreTake(CONS_Mutex, 25))
      // { Format_String(CONS_UART_Write, Line);
      //   xSemaphoreGive(CONS_Mutex); }
    }
    return; }
*/
  return; }

#ifdef WITH_FANET
// convert FANET air-position packet into OGN position packet
static int FNT2OGN(OGN1_Packet &OGN, const FANET_Packet &FNT, uint8_t Sec=63)
{ if(FNT.getMsgType()!=1) return 0;                   // we can ony convert airborne position packets
  OGN.Clear();
  OGN.HeaderWord=0;
  OGN.Header.Address =FNT.getAddr();
  OGN.Header.AddrType=FNT.getAddrType();
  OGN.calcAddrParity();
  OGN.Position.FixQuality=2;
  OGN.Position.FixMode=1;
  OGN.EncodeDOP(0);
  OGN.Position.Time=Sec;
  uint8_t Idx=FNT.getMsgOfs(); uint8_t AcftType=FNT.Byte[Idx+7]>>4;
  OGN.Position.AcftType=AcftType_FNTtoOGN(AcftType);
  OGN.EncodeLatitude(Coord_FNTtoOGN(FNT.getLat(FNT.Byte+Idx)));
  OGN.EncodeLongitude(Coord_FNTtoOGN(FNT.getLon(FNT.Byte+Idx+3)));
  int16_t Alt = FNT.getAltitude(FNT.Byte+Idx+6);
  OGN.EncodeAltitude(Alt);
  OGN.EncodeSpeed((FNT.getSpeed(FNT.Byte[Idx+8])*89+32)>>6);
  OGN.EncodeClimbRate(FNT.getClimb(FNT.Byte[Idx+9]));
  OGN.Position.Heading = (uint16_t)FNT.Byte[Idx+10]<<2;
  if((Idx+11)<FNT.Len) OGN.EncodeTurnRate(FNT.getTurnRate(FNT.Byte[Idx+11])*10/4);
                else   OGN.clrTurnRate();
  if((Idx+12)<FNT.Len)
  { int16_t dAlt = FNT.getQNE(FNT.Byte[Idx+12]);
    Alt+=dAlt;
    OGN.EncodeStdAltitude(Alt); }
  else OGN.clrBaro();
  return 1; }

static void DecodeRxPacket(FANET_RxPacket *RxPkt)
{ uint8_t RxPacketIdx  = OGN_RelayQueue.getNew();
  OGN_RxPacket<OGN_Packet> *RxPacket = OGN_RelayQueue[RxPacketIdx];
  uint32_t SlotTime = RxPkt->SlotTime();
  if(FNT2OGN(RxPacket->Packet, *RxPkt, SlotTime%60)<=0) return;
  RxPacket->RxRSSI = -2*RxPkt->RSSI;
  RxPacket->RxProt = LookRxProt_FNT;
  ProcessRxOGN(RxPacket, RxPacketIdx, SlotTime, 0); }
#endif

// -------------------------------------------------------------------------------------------------------------------

// -------------------------------------------------------------------------------------------------------------------

#ifdef __cplusplus
  extern "C"
#endif
void vTaskPROC(void* pvParameters)
{
#if defined(WITH_MOBILE) && defined(WITH_WIFI)
  MOBILE_Init();
#endif
  OGN_RelayQueue.Clear();
  ADSL_RelayQueue.Clear();

#ifdef WITH_LOOKOUT
  Look.Clear();
#endif

  OGN_TxPacket<OGN_Packet> PosPacket;                                  // position packet
  OGN_Packet        PrevLoggedPacket;                                  // most recent logged packet
  uint32_t                 PosTime=0;                                  // [sec] when the position was recorded
  OGN_TxPacket<OGN_Packet> StatPacket;                                 // status report packet
  // OGN_TxPacket<OGN_Packet> InfoPacket;                                 // information packet

  for( ; ; )
  { vTaskDelay(1);

#ifdef WITH_ODID_RX
    // OGN_RxPacket<OGN_Packet> RIDPacketOGN;
    // ADSL_RxPacket RIDPacketADSL;
    static bool RelayADSL=0;
    for( ; ; )
    { RelayADSL = !RelayADSL;
      if(RelayADSL && Parameters.FreqPlan<=1)
      { ///
        uint8_t RxPacketIdx=ADSL_RelayQueue.getNew();      // reserve a slot only for a converted position
        ADSL_RxPacket *RxPacket=ADSL_RelayQueue[RxPacketIdx];
        int Ret=ODID_RX_GetPacket(*RxPacket, GPS_GeoidSepar/10);
        if(Ret<0) break;
        if(Ret==0) continue;
        RxPacket->RxProt = LookRxProt_RID;
        // *RxPacket=RIDPacketADSL;
#ifdef DEBUG_RID
        Serial.printf("RID ADSL %02X:%06lX #%u %ddBm [%2d]\n",
                    RxPacket->Packet.getAddrType(), (unsigned long)RxPacket->Packet.getAddress(),
                    RxPacket->RxChan, -((int16_t)RxPacket->RxRSSI)/2, RxPacketIdx);
#endif
        ProcessRxADSL(RxPacket, RxPacketIdx, TimeSync_Time(), 1); }
      else
      { ///
        uint8_t RxPacketIdx=OGN_RelayQueue.getNew();      // reserve a slot only for a converted position
        OGN_RxPacket<OGN_Packet> *RxPacket=OGN_RelayQueue[RxPacketIdx];
        int Ret=ODID_RX_GetPacket(*RxPacket, GPS_GeoidSepar/10);
        if(Ret<0) break;
        if(Ret==0) continue;
        RxPacket->RxProt = LookRxProt_RID;
        // *RxPacket=RIDPacketOGN;
#ifdef DEBUG_RID
        Serial.printf("RID OGN1  %d:%06lX #%u %ddBm [%2d]\n",
                    RxPacket->Packet.Header.AddrType, (unsigned long)RxPacket->Packet.Header.Address,
                    RxPacket->RxChan, -((int16_t)RxPacket->RxRSSI)/2, RxPacketIdx);
#endif
        ProcessRxOGN(RxPacket, RxPacketIdx, TimeSync_Time(), 1); }
    }
#endif

    for( ; ; )
    { FSK_RxPacket *RxPkt = FSK_RxFIFO.getRead();                        // check for new received packets
      if(RxPkt==0) break;                                                // if there is a new received packet
#ifdef DEBUG_PRINT
      if(xSemaphoreTake(CONS_Mutex, 25))
      { Format_UnsDec(CONS_UART_Write, TimeSync_Time()%60, 2);
        CONS_UART_Write('.');
        Format_UnsDec(CONS_UART_Write, TimeSync_msTime(), 3);
        Format_String(CONS_UART_Write, " FSK_RxFIFO -> ");
        RxPkt->Print(CONS_UART_Write);
        // CONS_UART_Write('\r'); CONS_UART_Write('\n');
        xSemaphoreGive(CONS_Mutex); }
#endif
      DecodeRxPacket(RxPkt);                                            // decode and process the received packet
      FSK_RxFIFO.Read(); }                                              // remove this packet from the queue
#ifdef WITH_FANET
    for( ; ; )
    { FANET_RxPacket *RxPkt = FNT_RxFIFO.getRead();                     // check for new received packets
      if(RxPkt==0) break;                                               // if there is a new received packet
      DecodeRxPacket(RxPkt);                                            // decode and process the received packet
      FNT_RxFIFO.Read(); }                                              // remove this packet from the queue
#endif
    static uint32_t PrevSlotTime=0;                                     // remember previous time slot to detect a change
    uint32_t     Time;                                                  // [sec] time slot
    TickType_t msTime;                                                  // [msec]
    TimeSync_Time(Time, msTime);
    uint32_t SlotTime=Time;
    if(msTime<200) SlotTime--;                                          // lasts up to 0.200sec after the PPS
/*
#ifdef WITH_GPS_UBX
    if(msTime<250) SlotTime--;                                          // lasts up to 0.300sec after the PPS
#endif
#ifdef WITH_GPS_PCAS
    if(msTime<250) SlotTime--;                                          // lasts up to 0.300sec after the PPS
#endif
#ifdef WITH_GPS_MTK
    if(msTime<250) SlotTime--;                                          // lasts up to 0.300sec after the PPS
#endif
*/
    if(SlotTime==PrevSlotTime) continue;                                // stil same time slot, go back to RX processing
    // Serial.printf("PROC: %u(%u)\n", SlotTime, PrevSlotTime);

    PrevSlotTime=SlotTime;                                              // new slot started
                                                                        // this part of the loop is executed only once per slot-time
    uint8_t BestIdx; int16_t BestResid;
#ifdef WITH_MAVLINK
    GPS_Position *Position = GPS_getPosition(BestIdx, BestResid, (SlotTime-1)%60, 0);
#else
    GPS_Position *Position = 0;
    for(uint8_t Try=0; Try<5; Try++)
    { Position = GPS_getPosition(BestIdx, BestResid, SlotTime%60, 0); // get GPS position which isReady
      if(Position && BestResid==0) break;
      vTaskDelay(20); }
#endif
#ifdef DEBUG_PRINT  ///
    if(xSemaphoreTake(CONS_Mutex, 25))
    { Serial.printf("%10u:%4d GPS_getPosition([%u], %+d, %u, 0)\n", Time, msTime, BestIdx, BestResid, SlotTime%60);
      xSemaphoreGive(CONS_Mutex); }
#endif
#ifdef WITH_GDL90
    GDL_HEARTBEAT.Clear();
    GDL_HEARTBEAT.Initialized=1;
    GDL_HEARTBEAT.AddrType = Parameters.AddrType!=1;
    /// GDL_HEARTBEAT.LowBatt = ;
    if(Position)
    { if(Position->isTimeValid())
      { GDL_HEARTBEAT.UTCvalid=1;
        if(Position->isDateValid()) GDL_HEARTBEAT.setTimeStamp(SlotTime);
        if(Position->isValid()) GDL_HEARTBEAT.PosValid = 1; }
    }
    GDL_GEOMALT.Clear();
    Position->Encode(GDL_GEOMALT);
    GDL_REPORT.Clear();
    GDL_REPORT.setAddress(Parameters.Address);
    GDL_REPORT.setAddrType(Parameters.AddrType!=1);
    GDL_REPORT.setAcftTypeOGN(Parameters.AcftType);
    if(Parameters.Reg[0]) GDL_REPORT.setAcftCall(Parameters.Reg);
                     // else GDL_REPORT.setAcftCall();
    if(Position && Position->isValid()) Position->Encode(GDL_REPORT);
    if(xSemaphoreTake(CONS_Mutex, 25))
    { GDL_HEARTBEAT.Send(CONS_UART_Write);
      GDL_REPORT.Send(CONS_UART_Write);
      xSemaphoreGive(CONS_Mutex); }
#endif
    if(Position)
    { Position->EncodeStatus(StatPacket.Packet);             // encode GPS altitude and pressure/temperature/humidity
#ifdef WITH_NRF52
      if(!StatPacket.Packet.hasTemperature()) StatPacket.Packet.EncodeTemperature(readMCUtemperature());
#endif
#ifdef WITH_SX1276
      if(!StatPacket.Packet.hasTemperature()) StatPacket.Packet.EncodeTemperature((int16_t)Radio_ChipTemperature*10);
#endif
      /* Flight.Process(*Position); */ }                     // flight monitor: takeoff/landing
    else
    { StatPacket.Packet.Status.FixQuality=0; StatPacket.Packet.Status.Satellites=0; } // or lack of the GPS lock

    { uint8_t SatSNR = (GPS_SatSNR+2)/4;                     // encode number of satellites and SNR in the Status packet
      if(SatSNR>8) { SatSNR-=8; if(SatSNR>31) SatSNR=31; }
              else { SatSNR=0; }
      StatPacket.Packet.Status.SatSNR = SatSNR; }

    // if(Position && Position->isTimeValid() && Position->isDateValid()) PosTime=Position->getUnixTime();
    //                                                              else  PosTime=0;

    if( Position && Position->isReady && (!Position->Sent) && Position->isValid() )
    { int16_t AverSpeed=GPS_AverageSpeed();                           // [0.1m/s] average speed, including the vertical speed
      if(Parameters.FreqPlan==0)
        Radio_FreqPlan.setPlan(Position->Latitude, Position->Longitude); // set the frequency plan according to the GPS position
      else Radio_FreqPlan.setPlan(Parameters.FreqPlan);

      { uint8_t NewGhostSilent = 0;
        if(Parameters.GhostMode==1) NewGhostSilent = Radio_PktRate==0;       // traffic-triggered Ghost mode
        else if(Parameters.GhostMode>=2) NewGhostSilent = !GhostAltitudeActive(SlotTime); // altitude-triggered Ghost mode
        if(NewGhostSilent!=GhostSilent)                                 // if change of state then
        { XorShift32(Random.RX);
          if(Parameters.AddrType==0) Parameters.Address = Parameters.Address^Random.RX; // random-ID if enabled
          GhostSilent=NewGhostSilent; }
      }
      PosTime=Position->getUnixTime();
      PosPacket.Packet.HeaderWord=0;
      PosPacket.Packet.Header.Address    = Parameters.Address;         // set address
      PosPacket.Packet.Header.AddrType   = Parameters.AddrType;        // address-type
#ifdef WITH_ENCRYPT
      if(Parameters.Encrypt)                                           // if position encryption is requested
      { PosPacket.Packet.Header.Encrypted = 1; }                       // then set the flg in the header
#endif // WITH_ENCRYPT
      PosPacket.Packet.calcAddrParity();                               // parity of (part of) the header
      if(BestResid==0) Position->Encode(PosPacket.Packet);             // encode position/altitude/speed/etc. from GPS position
      else                                                             // extrapolate the position when if not at an exact UTC second
      { while(BestResid>=500) BestResid-=1000;                         // remove full seconds
        Position->Encode(PosPacket.Packet, BestResid); }
      PosPacket.Packet.Position.AcftType = Parameters.AcftType;        // aircraft-type
      PosPacket.Packet.Position.Stealth = Parameters.Stealth;
#ifdef DEBUG_PRINT
      if(xSemaphoreTake(CONS_Mutex, 25))
      { uint8_t Len=PosPacket.Packet.WriteAPRS(Line, PosTime);         // print on the console as APRS message
        Line[Len++]='\n'; Line[Len]=0;
        Format_String(CONS_UART_Write, Line, 0, Len);
        xSemaphoreGive(CONS_Mutex); }
#endif // DEBUG_PRINT
      OGN_TxPacket<OGN_Packet> *TxPacket = OGN_TxFIFO.getWrite();
      TxPacket->Packet = PosPacket.Packet;                             // copy the position packet to the TxFIFO

#ifdef WITH_ENCRYPT
      if(Parameters.Encrypt) TxPacket->Packet.Encrypt(Parameters.EncryptKey); // if encryption is requested then encrypt
                        else TxPacket->Packet.Whiten();                       // otherwise only whiten
#else // WITH_ENCRYPT
      TxPacket->Packet.Whiten();                                              // just whiten if there is no encryption
#endif // WITH_ENCRYPT
      TxPacket->calcFEC();                                                    // calculate FEC code
      bool FloatAcft = Parameters.AcftType==3 || ( Parameters.AcftType>=0xB && Parameters.AcftType<=0xD);  // heli, balloon or drone
      XorShift32(Random.RX);
      static uint8_t TxBackOff=0;
      if(TxBackOff) TxBackOff--;
      else
      { if(Parameters.TxOGN && !GhostSilent) OGN_TxFIFO.Write();                            // complete the write into the TxFIFO
        TxBackOff = 0;
        if(LookOut_AlarmLevel==0 && AverSpeed<10 && !FloatAcft) TxBackOff += 3+(Random.RX&0x1);
        if(Radio_TxCredit<=0) TxBackOff+=1; }
      Position->Sent=1;
#ifdef WITH_ADSL
      XorShift32(Random.RX);
      ADSL_Packet *AdslPacket=0;                                               // keep the pointer to the
      { static uint8_t TxBackOff=0;
        if(TxBackOff) TxBackOff--;
        else if(Parameters.TxADSL && Parameters.AcftType<15                    // no ADS-L position for fix-object
                && !GhostSilent
                && (Radio_FreqPlan.Plan<=1 || Radio_FreqPlan.Plan==4))         // ADS-L only in Europe/Africa or NZ
        { AdslPacket = ADSL_TxFIFO.getWrite();
          AdslPacket->Init();
          AdslPacket->setAddress (Parameters.Address);
          AdslPacket->setAddrTypeOGN(Parameters.AddrType);
          AdslPacket->setRelay(0);
          AdslPacket->setAcftTypeOGN(Parameters.AcftType);
          Position->Encode(*AdslPacket);                                       // encode position packet from the GPS
          AdslPacket->Scramble();
          AdslPacket->setCRC24();
#if defined(WITH_MOBILE) && defined(WITH_WIFI)
          MOBILE_SendADSL(*AdslPacket);                                        // send own position packet to the mobile network
#endif
          ADSL_TxFIFO.Write();
          if(AverSpeed<10 && !FloatAcft) TxBackOff += 3+(Random.RX&0x1);       // if stationary then don't transmit position every second
          if(Radio_TxCredit<=0) TxBackOff+=1; }
      }
#endif
#ifdef WITH_FANET
      static uint8_t FNTbackOff=0;
      if(FNTbackOff) FNTbackOff--;
      else if(Parameters.TxFNT && Parameters.AcftType<15
              && !GhostSilent && Position->isValid()
              && Radio_FreqPlan.Plan<=4)
      { FANET_Packet *Packet = FNT_TxFIFO.getWrite();
        Packet->setAddress(Parameters.Address);
        Position->EncodeAirPos(*Packet, Parameters.AcftType, !Parameters.Stealth);
        FNT_TxFIFO.Write();
        XorShift32(Random.RX);
        uint8_t TxPeriod=8; if(Radio_FreqPlan.Plan>1) TxPeriod=4;                //
        FNTbackOff = TxPeriod+(Random.RX%3); }                                   // every 10 or 5 sec
#endif // WITH_FANET
#ifdef WITH_MESHT
      static uint8_t MSHbackOff=0;
      if(MSHbackOff) MSHbackOff--;
      else if(Parameters.TxMSHT && Position->isValid() && Radio_FreqPlan.Plan<=1 && MSH_TxFIFO.Full()==0)
      { MESHT_Packet *Packet = MSH_TxFIFO.getWrite();
        int OK=getMeshtPacket(Packet, Position);
        if(OK)
        { MSH_TxFIFO.Write();
          XorShift32(Random.RX);                                              // random for next packet time
          MSHbackOff = 20+(Random.RX%21);                                     // minimum 20..40 seconds
          if(Parameters.AcftType) MSHbackOff+=300; }
      }
#endif // WITH_MESHT
#ifdef WITH_PAW
      XorShift32(Random.RX);
      static uint8_t PAW_BackOff=0;
      if(PAW_BackOff) PAW_BackOff--;
      else if(Parameters.TxOGN && !GhostSilent && Position->isValid() && Radio_FreqPlan.Plan<=1 && PAW_TxFIFO.Full()==0)
      { PAW_Packet *TxPacket = PAW_TxFIFO.getWrite();                    // get place for a new PAW packet in the transmitter queue
        int Good=TxPacket->Read(PosPacket.Packet);                       // convert OGN position packet to PilotAware
        if(Good)
        { TxPacket->Whiten();
          PAW_TxFIFO.Write();                                            // complete the write into the transmitter queue
          PAW_BackOff = 3+Random.RX%3; }                                 // randomly choose time to transmit next PAW packet
      }
#endif

#ifdef WITH_LOOKOUT
      Look.GeoidSepar = Position->GeoidSeparation/10;                 // [m]
      // process own position, get the most dangerous target
      const LookOut_Target *Tgt=Look.ProcessOwn(PosPacket.Packet, PosTime);
#ifdef WITH_PFLAA
#ifdef WITH_BLE_SPP
      if(xSemaphoreTake(BLE_Mutex, 25))
      { Look.WritePFLA(BLE_UART_Write, BLE_UART_Free());
        xSemaphoreGive(BLE_Mutex); }
#endif
#ifdef CONS_OUTPUT
      if(Parameters.Verbose>0)
      { if(CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 25))
        { Look.WritePFLA(CONS_UART_Write, CONS_UART_Free());        // produce PFLAU and PFLAA for all tracked targets
          xSemaphoreGive(CONS_Mutex); }
        Look.WritePFLA(SysLog_Line, 0, 25, 1);                            // write all PFLA'a to the console/sys-log
      }
#endif
#else // WITH_PFLAA
      { uint8_t Len=Look.WritePFLAU(Line);                                // $PFLAU, overall status
#ifdef WITH_BLE_SPP
        if(Len>0 && xSemaphoreTake(BLE_Mutex, 25))
        { if(BLE_UART_Free()>Len) Format_String(BLE_UART_Write, Line, 0, Len);
          xSemaphoreGive(BLE_Mutex); }
#endif
#ifdef CONS_OUTPUT
        if(Parameters.Verbose>0 && CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 25))
        { if(CONS_UART_Free()>Len) Format_String(CONS_UART_Write, Line, 0, Len);
          xSemaphoreGive(CONS_Mutex); }
#endif
        SysLog_Line(Line, Len, 0, 25, 1);
      }
#endif // WITH_PFLAA
      uint8_t Warn = 0;
      if(Tgt) Warn = Tgt->WarnLevel;                                       // what is the warning level ?
      LookOut_AlarmLevel=Warn;
      if( (Warn>0) /* && (AverSpeed>=10) */ )                                    // if non-zero warning level and we seem to be moving
      { // int16_t RelBearing = Look.getRelBearing(Tgt);                      // relative bearing to the Target
        // int8_t Bearing = (12*(int32_t)RelBearing+0x8000)>>16;              // [-12..+12]
#ifdef WITH_FLASHER
        if(Warn>0) Flasher_Play(Flasher_PattDouble);
        if(Warn>1) Flasher_Play(Flasher_PattDouble);
        if(Warn>2) Flasher_Play(Flasher_PattDouble);
#endif
#ifdef WITH_BEEPER                                                         // make the sound according to the level
        static uint8_t NearBackOff=0;
        if(Warn==0)
        { if(AlarmThresh<=1)
          { uint8_t NearAcft=Look.countNearAcft();
            if(NearAcft)
            { if(NearBackOff) NearBackOff--;
              else { Play(Play_Vol_1 | Play_Oct_1 | 0, 50); NearBackOff=10; }
            }
            else NearBackOff=10;
          }
        }
        else if(Warn<=1)
        { if(AlarmThresh<=1)
          { Play(Play_Vol_1 | Play_Oct_1 | 4, 200); }
        }
        else if(Warn<=2)
        { if(AlarmThresh<=2)
          { Play(Play_Vol_3 | Play_Oct_1 | 8, 150); Play(Play_Oct_1 | 8, 150);
            Play(Play_Vol_3 | Play_Oct_1 | 8, 150); }
        }
        else if(Warn<=3)
        { if(AlarmThresh<=3)
          { Play(Play_Vol_3 | Play_Oct_1 |11, 100); Play(Play_Oct_1 |11, 100);
            Play(Play_Vol_3 | Play_Oct_1 |11, 100); Play(Play_Oct_1 |11, 100);
            Play(Play_Vol_3 | Play_Oct_1 |11, 100); }
        }

#endif // WITH_BEEPER
#ifdef WITH_SOUND
        Sound_TrafficWarn(Tgt);
#endif // WITH_SOUND
      }
#else  // WITH_LOOKOUT
#ifdef WITH_PFLAA
      { uint8_t Len=Look.WritePFLAU(Line);                                // $PFLAU, overall status
#ifdef WITH_BLE_SPP
        if(Len>0 && xSemaphoreTake(BLE_Mutex, 25))
        { if(BLE_UART_Free()>Len) Format_String(BLE_UART_Write, Line, 0, Len);
          xSemaphoreGive(BLE_Mutex); }
#endif
#ifdef CONS_OUTPUT
        if(Parameters.Verbose>0 && CONS_UART_isConnected() && xSemaphoreTake(CONS_Mutex, 25))
        { if(CONS_UART_Free()>Len) Format_String(CONS_UART_Write, Line, 0, Len);
          xSemaphoreGive(CONS_Mutex); }
#endif
        SysLog_Line(Line, Len, 0, 25, 1);
      }
#endif // WITH_PFLAA
#endif // WITH_LOOKOUT
      bool isSignif = OGN_isSignif(&(PosPacket.Packet), &PrevLoggedPacket);
      if(isSignif)
      {
#ifdef WITH_APRS
        APRStx_FIFO.Write(PosPacket);
#endif // WITH_APRS
#ifdef WITH_LOG
        FlashLog(&PosPacket, PosTime);  // log own OGN position packet
#endif // WITH_LOG
        PrevLoggedPacket = PosPacket.Packet;
      }
    } else // if GPS position is not complete, contains no valid position, etc.
    { if((SlotTime-PosTime)>=30) { PosPacket.Packet.Position.Time=0x3F; } // if no valid position for more than 30 seconds then set the time as unknown for the transmitted packet
      OGN_TxPacket<OGN_Packet> *TxPacket = OGN_TxFIFO.getWrite();
      TxPacket->Packet = PosPacket.Packet;                            // copy the position packet
      TxPacket->Packet.Whiten(); TxPacket->calcFEC();                 // whiten and calculate FEC code
#ifdef DEBUG_PRINT
      if(xSemaphoreTake(CONS_Mutex, 25))
      { Format_UnsDec(CONS_UART_Write, PosTime);
        Format_String(CONS_UART_Write, " (_) TxFIFO <- ");
        Format_Hex(CONS_UART_Write, TxPacket->Packet.HeaderWord);
        CONS_UART_Write('\r'); CONS_UART_Write('\n');
        xSemaphoreGive(CONS_Mutex); }
#endif // DEBUG_PRINT
      XorShift32(Random.RX);
      if(!GhostSilent && PosTime && ((Random.RX&0x7)==0) )               // send if some position in the packet and at 1/8 normal rate
        OGN_TxFIFO.Write();                                              // complete the write into the TxFIFO
      if(Position) Position->Sent=1;
    }
#ifdef DEBUG_PRINT
    // char Line[128];
    Line[0]='0'+OGN_TxFIFO.Full(); Line[1]=' ';                  // print number of packets in the TxFIFO
    OGN_RelayQueue.Print(Line+2);                                   // dump the relay queue
    if(xSemaphoreTake(CONS_Mutex, 25))
    { Format_String(CONS_UART_Write, Line);
      xSemaphoreGive(CONS_Mutex); }
#endif // DEBUG_PRINT

#ifdef WITH_FANET
    if(Parameters.Pilot[0] && (SlotTime&0xFF)==(Random.RX&0xFF) )              // every 256sec
    { FANET_Packet *FNTpkt = FNT_TxFIFO.getWrite();
      FNTpkt->setAddress(Parameters.Address);
      FNTpkt->setName(Parameters.Pilot);
      XorShift32(Random.RX);
      FNT_TxFIFO.Write(); }
#endif // WITH_FANET

    StatPacket.Packet.HeaderWord=0;
    StatPacket.Packet.Header.Address    = Parameters.Address;    // set address
    StatPacket.Packet.Header.AddrType   = Parameters.AddrType;   // address-type
    StatPacket.Packet.Header.NonPos=1;
    StatPacket.Packet.calcAddrParity();                          // parity of (part of) the header
    StatPacket.Packet.Status.Hardware=HARDWARE_ID;
    StatPacket.Packet.Status.Firmware=SOFTWARE_ID;

    static uint8_t StatTxBackOff = 16;
    ReadStatus(StatPacket.Packet);                               // read status data and put them into the StatPacket
    XorShift32(Random.RX);                                       // generate a new random number
    if( StatTxBackOff==0 && OGN_TxFIFO.Full()<2 )                 // decide whether to transmit the status/info packet
    { OGN_TxPacket<OGN_Packet> *StatusPacket = OGN_TxFIFO.getWrite(); // ask for space in the Tx queue
      uint8_t doTx=1;
      if(!Parameters.GhostMode && Parameters.AddrType && Random.RX&0x10)  // decide to transmit info, not status packet
      { doTx=ReadInfo(StatPacket.Packet); }                      // and overwrite the StatPacket with the Info data
      if(doTx)
      { StatTxBackOff = GhostSilent ? 2+Random.RX%3:16+Random.RX%15;
#ifdef WITH_APRS
        APRStx_FIFO.Write(StatPacket);
#endif // WITH_APRS
#ifdef WITH_LOG
        FlashLog(&StatPacket, PosTime);                          // log own status packet
#endif // WITH_LOG
       *StatusPacket = StatPacket;                               // copy status packet into the Tx queue
        StatusPacket->Packet.Whiten();                           // whiten for transmission
        StatusPacket->calcFEC();                                 // calc. the FEC code
        OGN_TxFIFO.Write();                                      // finalize write into the Tx queue
      }
    }
    if(StatTxBackOff) StatTxBackOff--;

    while(OGN_TxFIFO.Full()<2 /* && LookOut_AlarmLevel==0 */ )          // any received OGN positions to be relayed ?
    { OGN_TxPacket<OGN_Packet> *RelayPacket = OGN_TxFIFO.getWrite();
      if(!GetRelayPacket(RelayPacket)) break;
// #if defined(WITH_MOBILE) && defined(WITH_WIFI)
//       MOBILE_SendOGN(RelayPacket->Packet);                       // note: the packet is scrambled here
// #endif
      OGN_TxFIFO.Write(); }

#ifdef WITH_ADSL
    { static uint8_t StatTxBackOff = 16;
      static uint8_t StatTxPkt = 0;
      XorShift32(Random.RX);
      if(StatTxBackOff) StatTxBackOff--;
      else if(Parameters.TxADSL && ADSL_TxFIFO.Full()<2 )         // decide whether to transmit the status/info packet
      { ADSL_Packet *Packet = ADSL_TxFIFO.getWrite();
        StatTxPkt++; if(StatTxPkt>3) StatTxPkt=0;
        if(getTelemetry(*Packet, Position, StatTxPkt))
        { Packet->Scramble();
          Packet->setCRC24();
#if defined(WITH_MOBILE) && defined(WITH_WIFI)
          MOBILE_SendADSL(*Packet);                      // send own status/info packet to the mobile network
#endif
          ADSL_TxFIFO.Write(); }
        StatTxBackOff = GhostSilent ? 2+Random.RX%3:10+Random.RX%5; }
    }
    while(ADSL_TxFIFO.Full()<2 /* && LookOut_AlarmLevel==0 */ ) // any received ADS-L pasition to be relayed ?
    { ADSL_Packet *RelayPacket = ADSL_TxFIFO.getWrite();
      if(!GetRelayPacket(RelayPacket)) break;
// #if defined(WITH_MOBILE) && defined(WITH_WIFI)
//       MOBILE_SendADSL(*RelayPacket);
// #endif
      ADSL_TxFIFO.Write(); }
#endif

#if defined(WITH_MOBILE) && defined(WITH_WIFI)
    MOBILE_Flush();
#endif

    CleanRelayQueue(SlotTime);

  }


}
