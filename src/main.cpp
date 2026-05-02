#include <Arduino.h>

// put function declarations here:
int myFunction(int, int);

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop()
{
  digitalWrite(LED_BUILTIN, LOW); // LED on (active low)
  delay(500);
  digitalWrite(LED_BUILTIN, HIGH); // LED off
  delay(500);
}