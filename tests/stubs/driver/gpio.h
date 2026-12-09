#pragma once
#include <cstdint>
typedef int gpio_num_t; enum gpio_mode_t{GPIO_MODE_OUTPUT=2};
int gpio_set_level(gpio_num_t,uint32_t); int gpio_set_direction(gpio_num_t,gpio_mode_t);
