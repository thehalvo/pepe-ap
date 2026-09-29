#ifndef AUDIO_DEVICE_MANAGER_H
#define AUDIO_DEVICE_MANAGER_H

#include "audio_hardware_interface.h"

namespace ap {

StatusCode initializeAudioDeviceManager(bool use_redundancy = true,
                                        bool use_simulator = false);
void shutdownAudioDeviceManager();
bool isAudioDeviceManagerOperational();
StatusCode performAudioDeviceBIT(const std::string& test_type);
StatusCode stopAudioOutput();

std::unique_ptr<AudioPlaybackHandle> playAudioTone(
    const ToneSpecification& specification,
    int priority);

std::unique_ptr<AudioPlaybackHandle> playAudioPattern(
    const PatternSpecification& specification,
    int priority);

std::unique_ptr<AudioPlaybackHandle> playAudioVoice(
    const VoiceParameters& parameters,
    int priority);

} // namespace ap

#endif
