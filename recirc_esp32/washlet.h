// struct Washlet, in a header so it is declared ahead of the prototypes the Arduino build adds (as hue_json.h does).
#pragma once
#include <Arduino.h>

struct Washlet { uint8_t mac[6]; uint32_t ip; int proto; int state; bool pending; int tries; unsigned long last_try; String err; };
