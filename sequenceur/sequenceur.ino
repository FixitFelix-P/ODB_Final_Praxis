#include "sequencer.h"

void setup() {
  sequencer::init();
}

void loop() {
  sequencer::tick();
}
