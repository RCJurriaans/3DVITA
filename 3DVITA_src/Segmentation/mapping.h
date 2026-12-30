#ifndef MAPPING_H
#define MAPPING_H

// Visual features -> synth parameters and a position in the room.
// This is the "music math" of the thesis, made continuous. Same rules as the
// browser rebuild (3dvita-web, src/mapping.js).

#include <vector>
#include "synth.h"

namespace audio{

	const float NEAR_METRES = 0.5f;
	const float FAR_METRES = 8.f;

	// What the grabber measures for one super pixel
	struct PatchFeatures{
		PatchFeatures();

		int count;				// pixels, 0 means the super pixel is empty
		float x, y;				// centre in pixels
		float hist[NUM_NOTES];	// hue votes: red, yellow, green, blue, pink
		float L, A, B;			// mean colour in CIELAB
		float chroma;			// mean saturation*value, 0..1
		float saturation;		// mean saturation, 0..1
		float texture;			// mean |grey - blurred grey|, 0..255
		float depth;			// metres, 0 means no measurement
	};

	struct MapOptions{
		MapOptions();

		int width, height;
		float invFocal;			// 1 / focal length in pixels (the Kinect constant)
		float floor;			// loudness of a patch that is neither changing nor standing out
		float fovea;			// how much quieter the edges of the view are than the centre
		float pulse;			// depth of the distance pulse
		float flatDepth;		// metres, used when there is no depth
		float noteThreshold;	// share of a patch a colour needs before it gets a note
	};

	class Mapper{
	public:
		// Fills one VoiceParams per patch. Call it once per frame: it remembers
		// the previous frame to hear what is changing.
		void map(const std::vector<PatchFeatures>& patches, const MapOptions& opts, std::vector<VoiceParams>& out);

	private:
		std::vector<float> prevL, prevA, prevB;
		std::vector<float> change;
		std::vector<bool> seen;
	};

}

#endif
