#ifndef VOICE_SYNTHESIS_ENGINE_H
#define VOICE_SYNTHESIS_ENGINE_H

#include "audio_hardware_interface.h"

namespace ap {

StatusCode initializeVoiceSynthesis();
void shutdownVoiceSynthesis();
int synthesizeVoiceMessage(const VoiceParameters& parameters,
                          int sample_rate,
                          std::vector<int16_t>& output_buffer);
int estimateVoiceMessageDuration(const std::string& message,
                                double speech_rate,
                                const std::string& voice_name);

} // namespace ap

#endif
