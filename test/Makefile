CC      = gcc
CFLAGS  = -Wall -Wextra -O2 -I../algo
LDFLAGS = -lm

TARGET  = sil_test
SRCS    = main.c ../algo/pid.c
OBJS    = $(SRCS:.c=.o)

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

run: $(TARGET)
	./$(TARGET)

clean:
	$(RM) $(OBJS) $(TARGET) $(TARGET).exe

.PHONY: all run clean
