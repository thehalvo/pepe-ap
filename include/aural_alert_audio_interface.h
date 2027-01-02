#ifndef AURAL_ALERT_AUDIO_INTERFACE_H
#define AURAL_ALERT_AUDIO_INTERFACE_H

#include "aural_alert_system.h"

namespace ap {

StatusCode initializeAuralAlertAudio();
void shutdownAuralAlertAudio();
StatusCode stopAuralAlertAudio();
bool isAuralAlertAudioPlaying();
std::chrono::milliseconds getAuralAlertAudioRemainingDuration();
StatusCode playAuralAlertWithHardware(const AuralAlertConfig& config,
                                     AuralAlertPriority priority,
                                     double master_volume,
                                     const std::string& voice_type,
                                     double speech_rate,
                                     std::shared_ptr<AnnunciationDelivery> delivery = {});

} // namespace ap

#endif
