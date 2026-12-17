// SDL3 playback through the default krnl sound server card.
// SPDX-License-Identifier: GPL-2.0-only

#include "SDL_internal.h"
#include "audio/SDL_sysaudio.h"

#include <fcntl.h>
#include <unistd.h>

struct SDL_PrivateAudioData {
    int fd;
    Uint64 deadline;
    Uint8 pcm[2048]; // One libc shared-memory write, at most 512 stereo S16 frames.
};

static bool KRNL_OpenDevice(SDL_AudioDevice *device)
{
    // The control endpoint describes the format consumed by pcmC0D0p.
    // Let SDL convert each application's stream without reconfiguring the card.
    char status[256];
    const int ctl = open("/dev/snd/controlC0", O_RDONLY);
    if (ctl < 0) {
        return SDL_SetError("Cannot open /dev/snd/controlC0");
    }
    const ssize_t n = read(ctl, status, sizeof(status) - 1);
    close(ctl);
    if (n <= 0) {
        return SDL_SetError("Cannot read krnl sound card format");
    }
    status[n] = '\0';
    const char *rate = SDL_strstr(status, " rate=");
    const char *channels = SDL_strstr(status, " ch=");
    const char *bits = SDL_strstr(status, " bits=");
    const int hz = rate ? SDL_atoi(rate + 6) : 0;
    const int ch = channels ? SDL_atoi(channels + 4) : 0;
    const int depth = bits ? SDL_atoi(bits + 6) : 0;
    if (hz < 4000 || hz > 192000 || (ch != 1 && ch != 2) || depth != 16) {
        return SDL_SetError("Unsupported krnl PCM format: %d Hz, %d channels, %d bits", hz, ch, depth);
    }

    device->hidden = SDL_calloc(1, sizeof(*device->hidden));
    if (!device->hidden) {
        return false;
    }
    device->hidden->fd = open("/dev/snd/pcmC0D0p", O_WRONLY);
    if (device->hidden->fd < 0) {
        return SDL_SetError("Cannot open /dev/snd/pcmC0D0p");
    }
    device->spec.freq = hz;
    device->spec.channels = ch;
    device->spec.format = SDL_AUDIO_S16LE;
    device->sample_frames = 512;
    SDL_UpdatedAudioDeviceFormat(device);
    return true;
}

static Uint8 *KRNL_GetDeviceBuf(SDL_AudioDevice *device, int *size)
{
    *size = device->buffer_size;
    return device->hidden->pcm;
}

static bool KRNL_WaitDevice(SDL_AudioDevice *device)
{
    // SDL calls WaitDevice after mixing, outside its device lock. Do the
    // synchronous IPC here so a slow sound server never holds the mix lock.
    struct SDL_PrivateAudioData *data = device->hidden;
    const Uint64 period = SDL_NS_PER_SECOND * device->sample_frames / device->spec.freq;
    const Uint64 start = SDL_GetTicksNS();
    if (data->deadline < start && start - data->deadline >= period) {
        data->deadline = start;
    }
    data->deadline += period;
    if (write(data->fd, data->pcm, device->buffer_size) != device->buffer_size) {
        return SDL_SetError("krnl PCM write failed");
    }
    // Some drivers accept queued samples immediately. Pace those against an
    // absolute deadline, counting time already spent in the server.
    const Uint64 now = SDL_GetTicksNS();
    if (now < data->deadline) {
        SDL_DelayNS(data->deadline - now);
    }
    return true;
}

static void KRNL_CloseDevice(SDL_AudioDevice *device)
{
    if (device->hidden) {
        if (device->hidden->fd >= 0) {
            close(device->hidden->fd);
        }
        SDL_free(device->hidden);
        device->hidden = NULL;
    }
}

static bool KRNL_InitAudio(SDL_AudioDriverImpl *impl)
{
    impl->OnlyHasDefaultPlaybackDevice = true;
    impl->OpenDevice = KRNL_OpenDevice;
    impl->GetDeviceBuf = KRNL_GetDeviceBuf;
    impl->WaitDevice = KRNL_WaitDevice;
    impl->CloseDevice = KRNL_CloseDevice;
    return true;
}

AudioBootStrap KRNL_AUDIO_bootstrap = {
    "krnl", "krnl PCM playback", KRNL_InitAudio, false, false
};
