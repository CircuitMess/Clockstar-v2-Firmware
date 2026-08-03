#ifndef CLOCKSTAR_V2_FIRMWARE_MEDIA_H
#define CLOCKSTAR_V2_FIRMWARE_MEDIA_H

#include <string>
#include <cstdint>

enum class MediaState : uint8_t {
	Stopped,
	Playing,
	Paused
};

struct MediaInfo {
	std::string title;
	std::string artist;
	std::string album;
	std::string appID;
};

#endif //CLOCKSTAR_V2_FIRMWARE_MEDIA_H
