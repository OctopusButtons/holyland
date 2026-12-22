/* The sound device going quiet and coming back (port/audio/output.c), as when a computer sleeps and wakes: the
   real output code on SDL's dummy sound driver (no sound is heard), with an SPU2 and a driver that only count */
#include <stdio.h>
#include <string.h>

#define SDL_MAIN_HANDLED
#include "../port/audio/output.c"

static int failures;

#define CHECK(cond)                                                                                                  \
    do {                                                                                                             \
        if (!(cond)) {                                                                                               \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #cond);                                               \
            failures++;                                                                                              \
        }                                                                                                            \
    } while (0)

PortOptions port_options;

static SDL_ThreadID game_thread;
static SDL_AtomicInt rendered;        /* SPU2 frames */
static SDL_AtomicInt device_rendered; /* of them, on the audio thread */
static SDL_AtomicInt ticks;
static SDL_AtomicInt inside;   /* threads in the SPU2 or the driver: never two */
static SDL_AtomicInt overlaps;
static uint64_t next_tick = 614448;

static void enter(void) {
    if (SDL_AddAtomicInt(&inside, 1) != 0) {
        SDL_AddAtomicInt(&overlaps, 1);
    }
}
static void leave(void) {
    SDL_AddAtomicInt(&inside, -1);
}

void spu2_reset(void) {}
uint64_t spu2_time(void) {
    return (uint64_t)SDL_GetAtomicInt(&rendered);
}
void spu2_render(int16_t *out, int frames) {
    enter();
    memset(out, 0, (size_t)frames * 4u);
    SDL_AddAtomicInt(&rendered, frames);
    if (SDL_GetCurrentThreadID() != game_thread) {
        SDL_AddAtomicInt(&device_rendered, frames);
    }
    leave();
}
void sd_reset(void) {}
void sd_set_clock(int on_device, int64_t offset) {
    (void)on_device;
    (void)offset;
}
void sd_set_time_render(void) {}
void fsiopsnd_reset(void) {}
uint64_t fsiopsnd_next_tick(void) {
    return next_tick;
}
void fsiopsnd_tick(uint64_t now) {
    (void)now;
    enter();
    next_tick += 614448;
    SDL_AddAtomicInt(&ticks, 1);
    leave();
}
void fsiopsnd_tick_device(void) {
    enter();
    SDL_AddAtomicInt(&ticks, 1);
    leave();
}
void fsiopsnd_resume_ticks(uint64_t now) {
    next_tick = now + 614448;
}
void port_audio_load_libsd(void) {}
void port_debug_audio_frames(const int16_t *frames, int count) {
    (void)frames;
    (void)count;
}
uint64_t port_ee_cycles(void) {
    return SDL_GetTicks() * 147456u;
}

/* The game's thread for up to `ms`, or until the clock is the one wanted (-1: all of it) */
static void play(uint32_t ms, int until_clock) {
    uint64_t end = SDL_GetTicks() + ms;

    while (SDL_GetTicks() < end && port_audio_device_clock() != until_clock) {
        uint64_t now = port_ee_cycles();

        while (port_audio_next_event() <= now) {
            port_audio_event(port_audio_next_event());
        }
        port_audio_sync(now);
        SDL_Delay(4);
    }
}

/* Heard again, at the right speed: the audio thread renders about a second of sound in a second */
static void check_plays(void) {
    int frames = SDL_GetAtomicInt(&device_rendered), count = SDL_GetAtomicInt(&ticks);

    CHECK(port_audio_device_clock());
    play(1000, -1);
    frames = SDL_GetAtomicInt(&device_rendered) - frames;
    count = SDL_GetAtomicInt(&ticks) - count;
    CHECK(frames > 36000 && frames < 60000);
    CHECK(count > 180 && count < 300);
}

int main(void) {
    SDL_AudioStream *first;
    int count;

    SDL_SetHint(SDL_HINT_AUDIO_DRIVER, "dummy");
    game_thread = SDL_GetCurrentThreadID();
    port_audio_init();
    if (device == NULL) {
        fprintf(stderr, "no dummy sound device: %s\n", SDL_GetError());
        return 1;
    }
    check_plays();

    /* quiet, then asking again by itself: the same device plays on */
    first = device;
    SDL_PauseAudioStreamDevice(device);
    play(2000, 0);
    CHECK(!port_audio_device_clock());
    count = SDL_GetAtomicInt(&ticks);
    play(500, -1); /* the music goes on unheard meanwhile */
    CHECK(SDL_GetAtomicInt(&ticks) - count > 90);
    if (device != NULL) {
        SDL_ResumeAudioStreamDevice(device);
    }
    play(1500, 1);
    CHECK(device == first);
    check_plays();

    /* quiet for good: opened anew */
    if (device != NULL) {
        SDL_PauseAudioStreamDevice(device);
    }
    play(2000, 0);
    CHECK(!port_audio_device_clock());
    play(6000, 1);
    check_plays();

    CHECK(SDL_GetAtomicInt(&overlaps) == 0);
    port_audio_finish();
    SDL_Quit();
    if (failures == 0) {
        printf("audio_device_lost: ok\n");
    }
    return failures != 0;
}
