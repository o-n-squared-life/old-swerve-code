#pragma once
#include <cstdint>
struct USBHost {void Task(){} void begin(){}};
struct USBHub {explicit USBHub(USBHost&){}};
struct USBHIDParser {explicit USBHIDParser(USBHost&){}};
struct JoystickController {
 explicit JoystickController(USBHost&){}
 explicit operator bool() const {return true;}
 bool available(){return false;}
 int getAxis(int){return 128;}
 uint32_t getButtons(){return 0;}
 void joystickDataClear(){}
};
