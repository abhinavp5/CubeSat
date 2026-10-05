#ifndef CONFIG_H
#define CONFIG_H

#include "adcs.h"
#include "queue.h"

namespace config {
// refactor configs later
struct adcs {
  Adcs *adcs;
  QueueHandle_t *queue;
};

} // namespace config

#endif
