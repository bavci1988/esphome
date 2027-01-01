import esphome.codegen as cg

CODEOWNERS = ["@bavci1988"]
DOMAIN = "libretiny_power_management"

PARTICIPANT_COUNT_DEFINE = "LIBRETINY_POWER_MANAGEMENT_PARTICIPANT_COUNT"

# Every component that registers a StandbyParticipant with the controller calls this once from its to_code
request_participant_slot = cg.slot_counter(PARTICIPANT_COUNT_DEFINE)
