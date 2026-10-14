CC      = gcc
CFLAGS  = -Wall -Wextra -O2 -I../algo -I.
LDFLAGS = -lm

TARGETS = sil_test arm_gravity_test

all: $(TARGETS)

sil_test: main.o ../algo/pid.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

arm_gravity_test: arm_gravity_test.o ../algo/arm_gravity_compensation.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

run: all
	./sil_test
	./arm_gravity_test

clean:
	$(RM) *.o ../algo/*.o $(TARGETS) $(TARGETS:=.exe)

.PHONY: all run clean
