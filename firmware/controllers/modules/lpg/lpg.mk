ifeq ($(MODULE_LPG),yes)
MODULES_INC += $(PROJECT_DIR)/controllers/modules/lpg
MODULES_CPPSRC += \
        $(PROJECT_DIR)/controllers/modules/lpg/lpg_controller.cpp \
        $(PROJECT_DIR)/controllers/modules/lpg/lpg_math.cpp \
        $(PROJECT_DIR)/controllers/modules/lpg/lpg_sensors.cpp \
        $(PROJECT_DIR)/controllers/modules/lpg/lpg_ltft.cpp
MODULES_INCLUDE += \#include "lpg_controller.h"\n
MODULES_LIST += LpgController,

# this define needs to be used in any file where the module is used (ie to not generate a compile error when we deactivate this module)
DDEFS += -DMODULE_LPG
endif
