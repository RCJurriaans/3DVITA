#ifndef AUDIOENGINE_H
#define AUDIOENGINE_H

#include <stdio.h>
#include <iostream>
#include <vector>

/* OpenAL headers */
#include <al.h>
#include <alc.h>
#include <alext.h>

#include <boost/thread.hpp>

#include "synth.h"

namespace audio{

	// OpenAL Soft mixes 256 sources by default. The grabber never asks for
	// more than 200 super pixels.
	const int MAX_VOICES = 200;

	// Plays one voice per super pixel, without stopping.
	//
	// Every voice is an OpenAL source that is fed small buffers from a thread
	// of its own. OpenAL still does the 3D placement, so the HRTF set-up is
	// the same as before. The frame loop only calls setVoices().
	class audioEngine{
	public:
		audioEngine();
		~audioEngine();

		// The newest parameters, one entry per super pixel. Voices that are
		// not in the list fade out. Returns right away.
		void setVoices(const std::vector<VoiceParams>& params);

		// Fades nothing, just stops. Called by the destructor.
		void stop();

		// How many voices the sound card gave us
		int voiceCount() const { return (int)sources.size(); }

	private:
		// 1024 samples is 23 ms. Three buffers queued per voice means a change
		// is heard after about 70 ms.
		static const int CHUNK = 1024;
		static const int QUEUED = 3;

		void run();

		// OpenAL variables
		ALCdevice* device;
		ALCcontext* context;
		std::vector<ALuint> sources;
		std::vector<ALuint> buffers;

		std::vector<Voice> voices;
		std::vector<bool> parked;

		// Shared between the frame loop and the audio thread
		boost::mutex mutex;
		std::vector<VoiceParams> targets;
		int wanted;

		boost::thread thread;
		volatile bool running;
	};

}

#endif