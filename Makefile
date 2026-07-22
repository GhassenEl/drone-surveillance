CC = gcc
CFLAGS = -Wall -Wextra -O2 -Iinclude -std=c11
LDFLAGS = -lm
ifeq ($(OS),Windows_NT)
  LDFLAGS += -lws2_32
  WEB = drone_web.exe
  CLI = drone_surveillance.exe
else
  WEB = drone_web
  CLI = drone_surveillance
endif

CORE = src/drone.c src/sensors.c src/surveillance.c src/mission.c src/sim.c

.PHONY: all clean run web cli

all: $(WEB) $(CLI)

$(WEB): src/server.c $(CORE)
	$(CC) $(CFLAGS) -o $@ src/server.c $(CORE) $(LDFLAGS)

$(CLI): src/main.c $(CORE)
	$(CC) $(CFLAGS) -o $@ src/main.c $(CORE) $(LDFLAGS)

web: $(WEB)
	./$(WEB)

cli: $(CLI)
	./$(CLI)

run: web

clean:
	rm -f $(WEB) $(CLI) src/*.o
