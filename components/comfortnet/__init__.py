"""ComfortNet / ClimateTalk receive-only bus monitor (glue component).

Usage in yaml:

    external_components:
      - source: github://smurf12345/comfortnet-esp32-thermostat@main
        components: [comfortnet]
        refresh: 1d

    comfortnet:

This only pulls comfortnet_monitor.h into the build; everything else
(UART start, sensors, logging) is wired up from yaml lambdas via the
cn:: helpers. The RX pin is set with a build flag, e.g.
    platformio_options:
      build_flags:
        - "-DCN_RX_GPIO=5"
"""

import esphome.codegen as cg
import esphome.config_validation as cv

CODEOWNERS = ["@smurf12345"]

CONFIG_SCHEMA = cv.Schema({})


async def to_code(config):
    cg.add_global(cg.RawStatement('#include "esphome/components/comfortnet/comfortnet_monitor.h"'))
