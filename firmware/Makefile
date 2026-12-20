# step_servo firmware — host-side build/test
# Hardware-independent core/ compiles with plain cc; no Pico SDK needed for tests.
# The RP2040 build lives in rp2040/ (CMake + Pico SDK): see README.
CC      ?= cc
CFLAGS  ?= -std=c11 -Wall -Wextra -Werror -O2
LDLIBS  := -lm
BUILD   := build
PROTO_SRC := core/sts_protocol.c core/control_table.c core/dispatch.c
SERVO_SRC := $(PROTO_SRC) core/mt6701.c core/tmc2209.c core/servo_units.c \
             core/nvstore.c core/motion.c core/torque_test.c core/servo.c
.PHONY: test clean sim
test: $(BUILD)/test_protocol $(BUILD)/test_dispatch $(BUILD)/test_servo
	@echo "=== test_protocol ===" && $(BUILD)/test_protocol
	@echo "=== test_dispatch ===" && $(BUILD)/test_dispatch
	@echo "=== test_servo ===" && $(BUILD)/test_servo
$(BUILD)/test_protocol: $(PROTO_SRC) test/test_protocol.c | $(BUILD)
	$(CC) $(CFLAGS) $(PROTO_SRC) test/test_protocol.c -o $@ $(LDLIBS)
$(BUILD)/test_dispatch: $(PROTO_SRC) test/test_dispatch.c | $(BUILD)
	$(CC) $(CFLAGS) $(PROTO_SRC) test/test_dispatch.c -o $@ $(LDLIBS)
$(BUILD)/test_servo: $(SERVO_SRC) core/*.h test/test_servo.c | $(BUILD)
	$(CC) $(CFLAGS) $(SERVO_SRC) test/test_servo.c -o $@ $(LDLIBS)
sim: $(BUILD)/sim_pty
$(BUILD)/sim_pty: $(SERVO_SRC) core/*.h test/sim_pty.c | $(BUILD)
	$(CC) $(CFLAGS) $(SERVO_SRC) test/sim_pty.c -o $@ $(LDLIBS)
$(BUILD):
	mkdir -p $(BUILD)
clean:
	rm -rf $(BUILD)
$(BUILD)/stream_eval: $(SERVO_SRC) core/*.h test/stream_eval.c test/stream_sim.h | $(BUILD)
	$(CC) $(CFLAGS) $(SERVO_SRC) test/stream_eval.c -o $@ $(LDLIBS)
stream-eval: $(BUILD)/stream_eval
	$(BUILD)/stream_eval
.PHONY: stream-eval
