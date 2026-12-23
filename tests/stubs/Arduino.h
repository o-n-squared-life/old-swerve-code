#pragma once
#include <cstddef>
#include <cstdint>
enum { LOW=0,HIGH=1,INPUT=0,INPUT_PULLUP=2,OUTPUT=3,CHANGE=4 };
enum { PA6=6,PA7=7,PA8=8,PB0=16,PB1=17,PB6=22,PB7=23,PB8=24,PB9=25,PB14=30,PB15=31 };
struct HardwareSerial {
 explicit operator bool() const {return true;}
 int availableForWrite(){return 64;}
 void begin(int){} int available(){return 0;} int read(){return 0;}
 size_t write(const uint8_t*,size_t n){return n;}
};
inline HardwareSerial Serial,Serial3,Serial4,Serial5;
inline uint32_t millis(){return 0;} inline uint32_t micros(){return 0;}
inline void pinMode(int,int){} inline int digitalRead(int){return 0;}
inline void analogWrite(int,int){} inline void noInterrupts(){} inline void interrupts(){}
inline int digitalPinToInterrupt(int n){return n;}
inline void attachInterrupt(int,void(*)(),int){}
