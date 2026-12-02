.DEFAULT_GOAL := run
MFOC_ROOT ?= ../..
MFOC_MOTOR_CONFIG ?= $(MFOC_ROOT)/port/template/motor_template.h
include $(MFOC_ROOT)/mfoc.mk

ifeq ($(origin CC),default)
    CC = gcc
endif

NUMERIC ?= FLOAT
BACKEND ?= POSITION
POSITION ?= $(if $(filter POSITION,$(BACKEND)),1,0)
SMO ?= $(if $(filter SMO,$(BACKEND)),1,0)
HFI ?= $(if $(filter HFI,$(BACKEND)),1,0)
FLUX ?= $(if $(filter FLUX,$(BACKEND)),1,0)
EKF ?= $(if $(filter EKF,$(BACKEND)),1,0)
IDENTIFY ?= 0
TRIG ?= LUT
MODEL_UPDATE ?= 0
PRELOAD ?= 0
OVERCURRENT ?= 0
SCENARIO ?= current
CSV ?=
CHECK ?= all
REGRESSION_ARGS ?=

ifeq ($(filter NONE POSITION SMO HFI FLUX EKF,$(BACKEND)),)
    $(error Unknown BACKEND: $(BACKEND))
endif
ifeq ($(filter LUT LIBM EXTERNAL,$(TRIG)),)
    $(error Unknown TRIG: $(TRIG))
endif

# Sensorless demonstrations expose only phase current and applied-voltage history.
ifneq ($(filter virtual virtual-regression virtual-pair,$(MAKECMDGOALS)),)
ifneq ($(filter SMO FLUX EKF,$(BACKEND)),)
ifneq ($(POSITION)$(HFI),00)
    $(error The sensorless virtual motor requires POSITION=0 and HFI=0)
endif
endif
endif

CONFIG_FLAGS = -DMFOC_PWM_PRELOAD_DELAY=$(PRELOAD) -DMFOC_MOTOR_SW_OVERCURRENT_ENABLE=$(OVERCURRENT) -DMFOC_NUMERIC_$(NUMERIC)=1 \
    -DMFOC_FEEDBACK_BACKEND=MFOC_FEEDBACK_$(BACKEND) \
    -DMFOC_FEEDBACK_ENABLE_POSITION=$(POSITION) \
    -DMFOC_FEEDBACK_ENABLE_SMO=$(SMO) -DMFOC_FEEDBACK_ENABLE_HFI=$(HFI) \
    -DMFOC_FEEDBACK_ENABLE_FLUX=$(FLUX) -DMFOC_FEEDBACK_ENABLE_EKF=$(EKF) \
    -DMFOC_IDENTIFICATION_ENABLE=$(IDENTIFY) \
    -DMFOC_MOTOR_MODEL_UPDATE_ENABLE=$(MODEL_UPDATE) \
    -DMFOC_TRIG_BACKEND=MFOC_TRIG_BACKEND_$(TRIG) $(MFOC_MOTOR_CONFIG_FLAGS)
CFLAGS += -std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off
LDLIBS += -lm

ifeq ($(OS),Windows_NT)
    SHELL = cmd.exe
    EXEEXT = .exe
endif

FEATURES = $(POSITION)$(SMO)$(HFI)$(FLUX)$(EKF)
PROFILE = $(NUMERIC)-$(BACKEND)-$(FEATURES)-id$(IDENTIFY)-$(TRIG)-model$(MODEL_UPDATE)-pre$(PRELOAD)-oc$(OVERCURRENT)$(if $(filter 1,$(mfoc_comm_selected)),-comm1)
PROGRAM = build/replay-$(PROFILE)$(EXEEXT)
VIRTUAL_PROGRAM = build/virtual-$(PROFILE)$(EXEEXT)
REGRESSION_PROGRAM = build/test-virtual-$(PROFILE)$(EXEEXT)
REGRESSION_SOURCE = $(MFOC_ROOT)/tests/motor/virtual_motor_regression_test.c
SIM_SOURCES = sim_pmsm.c $(MFOC_SOURCES)
VIRTUAL_DEPS = build/virtual-$(PROFILE).d
SOURCES = consumer.c $(MFOC_SOURCES)
DEPS = build/replay-$(PROFILE).d
CONFIG_STAMP = build/replay-$(PROFILE).motor-config
MOTOR_CONFIG = $(or $(MFOC_MOTOR_CONFIG_PATH),default)

ifeq ($(OS),Windows_NT)
    CONFIG_STAMP_WIN = $(subst /,\,$(CONFIG_STAMP))
    PREV_CONFIG := $(subst ",,$(shell if exist "$(CONFIG_STAMP_WIN)" type "$(CONFIG_STAMP_WIN)"))
else
    PREV_CONFIG := $(shell cat "$(CONFIG_STAMP)" 2>/dev/null)
endif

ifneq ($(PREV_CONFIG),$(MOTOR_CONFIG))
.PHONY: $(CONFIG_STAMP)
endif

.PHONY: all run
all: $(PROGRAM)

run: $(PROGRAM)
	./$(PROGRAM)

.PHONY: virtual virtual-regression virtual-pair virtual-matrix
virtual: $(VIRTUAL_PROGRAM)
	./$(VIRTUAL_PROGRAM) "$(SCENARIO)" $(if $(CSV),"$(CSV)")

virtual-regression: $(REGRESSION_PROGRAM)
	./$(REGRESSION_PROGRAM) "$(CHECK)" $(REGRESSION_ARGS)

# Both runs score their own truth; the second also checks the FLOAT measurements.
virtual-pair:
	$(MAKE) virtual-regression NUMERIC=FLOAT REGRESSION_ARGS="write build/float-$(BACKEND)-pre$(PRELOAD).txt"
	$(MAKE) virtual-regression NUMERIC=FIXED REGRESSION_ARGS="compare build/float-$(BACKEND)-pre$(PRELOAD).txt"

virtual-matrix:
	$(MAKE) virtual-pair BACKEND=POSITION OVERCURRENT=1 PRELOAD=0
	$(MAKE) virtual-pair BACKEND=SMO PRELOAD=0
	$(MAKE) virtual-pair BACKEND=FLUX PRELOAD=0
	$(MAKE) virtual-regression BACKEND=EKF NUMERIC=FLOAT PRELOAD=0
	$(MAKE) virtual-pair BACKEND=POSITION OVERCURRENT=1 PRELOAD=1
	$(MAKE) virtual-pair BACKEND=SMO PRELOAD=1
	$(MAKE) virtual-pair BACKEND=FLUX PRELOAD=1
	$(MAKE) virtual-regression BACKEND=EKF NUMERIC=FLOAT PRELOAD=1

$(VIRTUAL_PROGRAM): virtual_motor.c $(SIM_SOURCES) $(CONFIG_STAMP) Makefile $(MFOC_ROOT)/mfoc.mk | build
	$(CC) $(CPPFLAGS) $(CONFIG_FLAGS) $(CFLAGS) $(MFOC_INCLUDES) \
	    virtual_motor.c $(SIM_SOURCES) $(LDLIBS) -o $@
	$(CC) $(CPPFLAGS) $(CONFIG_FLAGS) $(CFLAGS) $(MFOC_INCLUDES) \
	    -MM -MP -MT "$@" virtual_motor.c $(SIM_SOURCES) > "$(VIRTUAL_DEPS)"

$(REGRESSION_PROGRAM): $(REGRESSION_SOURCE) virtual_motor.c $(SIM_SOURCES) $(CONFIG_STAMP) Makefile $(MFOC_ROOT)/mfoc.mk | build
	$(CC) $(CPPFLAGS) $(CONFIG_FLAGS) $(CFLAGS) $(MFOC_INCLUDES) \
	    $(REGRESSION_SOURCE) $(SIM_SOURCES) $(LDLIBS) -o $@
	$(CC) $(CPPFLAGS) $(CONFIG_FLAGS) $(CFLAGS) $(MFOC_INCLUDES) \
	    -MM -MP -MT "$@" $(REGRESSION_SOURCE) $(SIM_SOURCES) > "$@.d"

-include $(DEPS) $(VIRTUAL_DEPS) $(REGRESSION_PROGRAM).d

$(PROGRAM): $(SOURCES) $(CONFIG_STAMP) Makefile $(MFOC_ROOT)/mfoc.mk | build
	$(CC) $(CPPFLAGS) $(CONFIG_FLAGS) $(CFLAGS) $(MFOC_INCLUDES) \
	    $(SOURCES) $(LDLIBS) -o $@
	$(CC) $(CPPFLAGS) $(CONFIG_FLAGS) $(CFLAGS) $(MFOC_INCLUDES) \
	    -MM -MP -MT "$@" $(SOURCES) > "$(DEPS)"

$(CONFIG_STAMP): | build
ifeq ($(OS),Windows_NT)
	@echo "$(MOTOR_CONFIG)">"$(CONFIG_STAMP_WIN)"
else
	@printf '%s\n' "$(MOTOR_CONFIG)" > "$(CONFIG_STAMP)"
endif

build:
	mkdir build
