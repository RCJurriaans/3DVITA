#ifndef SYNTH_H
#define SYNTH_H

// The synth of the browser rebuild (3dvita-web, src/synth-worklet.js), in C++.
//
// 2014: render one second of samples per super pixel, per frame, then play
// them. Now: every super pixel has a voice that never stops. The frame loop
// only moves its parameters and the voice glides to the new values.
//
// Nothing in here needs OpenAL or OpenCV, so it can be built and tested on
// its own.

namespace audio{

	// Red, yellow, green, blue, pink
	const int NUM_NOTES = 5;
	// An octave down, the note itself, an octave up
	const int NUM_OCTAVES = 3;
	const int NUM_PARTIALS = NUM_NOTES*NUM_OCTAVES;
	const int SAMPLE_RATE = 44100;

	struct VoiceParams{
		VoiceParams();

		float note[NUM_NOTES];	// weight per colour
		float octave;			// -1 (octave down) .. +1 (octave up), continuous
		float cutoff;			// low-pass cutoff in Hz
		float noise;			// noise amplitude
		float gain;
		float pulseRate;		// Hz
		float pulseDepth;		// 0..1
		float position[3];		// metres, listener looks down -z, +x right, +y up
	};

	class Voice{
	public:
		Voice();

		// Gives the voice its own detune and phases. Two patches of the same
		// colour would otherwise play the exact same wave, and the ear fuses
		// identical signals into one source somewhere in between.
		void init(unsigned int seed);

		void setTarget(const VoiceParams& params);

		// Writes the next frames of this voice. Calls follow on each other
		// without a gap or a click.
		void render(short* out, int frames);

		// Where the voice is now, on its way to the target position
		const float* position() const { return current.position; }

		// True when the voice has faded out and is asked to stay silent
		bool silent() const;

	private:
		VoiceParams target;
		VoiceParams current;
		bool primed;
		float lastGain;
		double phase[NUM_PARTIALS];
		double step[NUM_PARTIALS];
		double pulsePhase;
		float lowpass1;
		float lowpass2;
		unsigned int random;
	};

}

#endif
