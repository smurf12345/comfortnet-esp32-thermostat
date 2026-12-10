from esphome import automation
import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_MAX_VALUE,
    CONF_MIN_VALUE,
    CONF_OPTIMISTIC,
    CONF_SET_ACTION,
    CONF_STEP,
)

comfortnet_diag_ns = cg.esphome_ns.namespace("comfortnet_diag")
FeedbackNumber = comfortnet_diag_ns.class_(
    "FeedbackNumber", number.Number, cg.Component
)


def validate_min_max(config):
    if config[CONF_MAX_VALUE] <= config[CONF_MIN_VALUE]:
        raise cv.Invalid("max_value must be greater than min_value")
    return config


CONFIG_SCHEMA = cv.All(
    number.number_schema(FeedbackNumber).extend(
        {
            cv.Required(CONF_MAX_VALUE): cv.float_,
            cv.Required(CONF_MIN_VALUE): cv.float_,
            cv.Required(CONF_STEP): cv.positive_float,
            cv.Optional(CONF_OPTIMISTIC, default=True): cv.boolean,
            cv.Required(CONF_SET_ACTION): automation.validate_automation(single=True),
        }
    ),
    validate_min_max,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await number.register_number(
        var,
        config,
        min_value=config[CONF_MIN_VALUE],
        max_value=config[CONF_MAX_VALUE],
        step=config[CONF_STEP],
    )
    cg.add(var.set_optimistic(config[CONF_OPTIMISTIC]))
    await automation.build_automation(
        var.get_set_trigger(), [(float, "x")], config[CONF_SET_ACTION]
    )
    cg.add_global(
        cg.RawStatement(
            '#include "esphome/components/comfortnet_diag/feedback_number.h"'
        )
    )
