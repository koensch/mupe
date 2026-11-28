# 2026-09-20 KS renamed serial.* fastnet.*
#      10-21 KS added GIT_VERSION stuff
#      11-01 KS renamed application binary 
#
CC      = gcc

# get GIT version ID
GIT_VERSION = \"$(shell git describe --abbrev=4 --dirty --always --tags)\"

# compiler flags (debug version)
CFLAGS  = -Wall -Wextra -std=gnu99 -pthread -D GIT_VER=$(GIT_VERSION) -fstack-protector -fsanitize=address -ggdb -O0 -Wpedantic

# compiler flags (production version)
#CFLAGS  = -Wall -Wextra -std=gnu99 -pthread -D GIT_VER=$(GIT_VERSION) -fstack-protector -fsanitize=address

LDFLAGS = -pthread -lcjson -lcrypto

SRC = main.c \
      config.c \
      logger.c \
      app_state.c \
      fastnet.c \
      nmea0183.c \
      bgnetio.c \
      ethernet.c \
      timer.c \
      webserver.c \
      nmea2000.c

H = config.h \
	logger.h \
	app_state.h \
	fastnet.h \
	nmea0183.h \
	bgnetio.h \
	ethernet.h \
	timer.h \
	webserver.h \
	nmea2000.h

OBJ = $(SRC:.c=.o)

all: mupe

mupe: $(OBJ) $(H)
	$(CC) $(CFLAGS) -o mupe $(OBJ) $(LDFLAGS)

clean:
	rm -f $(OBJ) app
