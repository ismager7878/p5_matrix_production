#include "Arduino.h"

namespace PinMaps {
  // Pin direction constants
  enum PinDirection {
    WRITE = 0,
    READ = 1,
    READ_WRITE = 2,
  };

  // Pin type constants
  enum PinType {
    SERVO = 11,
    DIST_SENSOR = 12,
    ON_OFF = 13,
    ADC_READ = 14,
    TF_SENSOR = 15
  };

  struct PinMapElement {
    String name;
    uint8_t pin;
    std::vector<uint8_t> pins;
    uint8_t direction;
    uint8_t type;

    PinMapElement(String n, uint8_t p, uint8_t d, uint8_t t)
        : name(n), pin(p), direction(d), type(t) {}
    
    PinMapElement(String n, std::vector<uint8_t> ps, uint8_t d, uint8_t t)
        : name(n), pin(ps.empty() ? 0 : ps[0]), pins(ps), direction(d), type(t) {}


  };
}