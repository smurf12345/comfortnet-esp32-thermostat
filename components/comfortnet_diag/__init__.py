"""ComfortNet / ClimateTalk diagnostic bus node (glue component).

Joins the bus next to the real thermostat as a Diagnostic Device (node type
0x1E) and asks the thermostat for its status on a timer. Read-only: it can
send ACKs, join/maintenance replies and empty "get" requests, nothing else.

Usage in yaml:

    external_components:
      - source: github://smurf12345/comfortnet-esp32-thermostat@main
        components: [comfortnet, comfortnet_diag]
        refresh: 1d

    comfortnet_diag:
      tx_pin: GPIO6
      rx_pin: GPIO5

This pulls comfortnet_diag.h (and comfortnet_monitor.h) into the build. Its
number platform provides feedback-backed setpoint controls; other controls are
wired from yaml lambdas via the ctd:: helpers. Use ctd::start() INSTEAD of
cn::start() - the node owns the UART.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins

CODEOWNERS = ["@smurf12345"]
AUTO_LOAD = ["comfortnet"]

CONF_TX_PIN = "tx_pin"
CONF_RX_PIN = "rx_pin"
CONF_NODE_TYPE = "node_type"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_TX_PIN): pins.internal_gpio_output_pin_number,
        cv.Required(CONF_RX_PIN): pins.internal_gpio_input_pin_number,
        # 0x1E = Diagnostic Device (default), 0x1D = Gateway. Never a thermostat.
        cv.Optional(CONF_NODE_TYPE, default=0x1E): cv.one_of(0x1D, 0x1E, int=True),
    }
)


async def to_code(config):
    cg.add_build_flag(f"-DCTD_TX_GPIO={config[CONF_TX_PIN]}")
    cg.add_build_flag(f"-DCTD_RX_GPIO={config[CONF_RX_PIN]}")
    cg.add_build_flag(f"-DCTD_NODE_TYPE={config[CONF_NODE_TYPE]}")
    cg.add_global(cg.RawStatement('#include "esphome/components/comfortnet_diag/comfortnet_diag.h"'))
    # ctd::menu_select(): template Selects whose options come from user-menu replies.
    cg.add_global(cg.RawStatement('#include "esphome/components/comfortnet_diag/menu_select.h"'))
