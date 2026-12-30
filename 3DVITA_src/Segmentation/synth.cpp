#include "synth.h"

#define _USE_MATH_DEFINES
#include <math.h>
#include <string.h>

namespace audio{

	// Table 4.2 of the thesis: red G4, yellow Bb4, green C5, blue D#5, pink F5
	static const float NOTE_FREQ[NUM_NOTES] = {392.00f, 466.16f, 523.25f, 622.25f, 698.46f};
	static const float OCTAVE[NUM_OCTAVES] = {0.5f, 1.f, 2.f};

	static const int TABLE_SIZE = 2048;
	static const int HARMONICS = 8;
	// A bit longer than one camera frame, so the steps between frames are
	// smoothed out
	static const float GLIDE_SECONDS = 0.1f;
	// Room for several voices on top of each other before the output clips
	static const float HEADROOM = 0.6f;

	static float table[TABLE_SIZE+1];
	static bool tableReady = false;

	// A pure sine through a low-pass only gets quieter, which is what the 2014
	// filter did in practice. The wave needs overtones for the filter to change
	// the timbre, so this is a soft sawtooth: harmonics 1..8 at 1/h.
	static void buildTable(){
		float peak = 0.f;
		for(int i=0; i<=TABLE_SIZE; i++){
			double v = 0.;
			for(int h=1; h<=HARMONICS; h++)
				v += sin((2*M_PI*h*i)/TABLE_SIZE)/h;
			table[i] = (float)v;
			peak = fabs(table[i])>peak ? (float)fabs(table[i]) : peak;
		}
		for(int i=0; i<=TABLE_SIZE; i++)
			table[i] /= peak;
		tableReady = true;
	}

	VoiceParams::VoiceParams(){
		for(int n=0; n<NUM_NOTES; n++)
			note[n] = 0.f;
		octave = 0.f;
		cutoff = 2000.f;
		noise = 0.f;
		gain = 0.f;
		pulseRate = 0.f;
		pulseDepth = 0.f;
		position[0] = 0.f;
		position[1] = 0.f;
		position[2] = -2.f;
	}

	Voice::Voice(){
		primed = false;
		lastGain = 0.f;
		init(1);
	}

	static unsigned int nextRandom(unsigned int& state){
		state ^= state << 13;
		state ^= state >> 17;
		state ^= state << 5;
		return state;
	}

	static double unit(unsigned int& state){
		return (nextRandom(state) & 0xffffff) / 16777216.0;
	}

	void Voice::init(unsigned int seed){
		if(!tableReady)
			buildTable();

		random = seed*2654435761u + 0x9e3779b9u;
		if(random==0)
			random = 1;

		// +-8 cents
		const double detune = pow(2.0, ((unit(random)-0.5)*16.0)/1200.0);
		pulsePhase = unit(random);
		for(int n=0; n<NUM_NOTES; n++){
			for(int o=0; o<NUM_OCTAVES; o++){
				const int i = n*NUM_OCTAVES + o;
				step[i] = (NOTE_FREQ[n]*OCTAVE[o]*detune)/SAMPLE_RATE;
				phase[i] = unit(random);
			}
		}
		lowpass1 = 0.f;
		lowpass2 = 0.f;
	}

	void Voice::setTarget(const VoiceParams& params){
		target = params;
		if(!primed){
			// Start where the patch is and fade in from silence. Without this
			// every voice would first fly in from the default position.
			current = params;
			current.gain = 0.f;
			primed = true;
		}
	}

	bool Voice::silent() const {
		return lastGain<1e-5f && current.gain<1e-5f && target.gain<1e-5f;
	}

	void Voice::render(short* out, int frames){
		const float glide = 1.f - (float)exp(-frames/(SAMPLE_RATE*GLIDE_SECONDS));
		for(int n=0; n<NUM_NOTES; n++)
			current.note[n] += (target.note[n]-current.note[n])*glide;
		current.octave     += (target.octave-current.octave)*glide;
		current.cutoff     += (target.cutoff-current.cutoff)*glide;
		current.noise      += (target.noise-current.noise)*glide;
		current.gain       += (target.gain-current.gain)*glide;
		current.pulseRate  += (target.pulseRate-current.pulseRate)*glide;
		current.pulseDepth += (target.pulseDepth-current.pulseDepth)*glide;
		for(int a=0; a<3; a++)
			current.position[a] += (target.position[a]-current.position[a])*glide;

		const float gain0 = lastGain;
		const float gain1 = current.gain;
		lastGain = gain1;
		if(gain0<1e-5f && gain1<1e-5f){
			memset(out, 0, frames*sizeof(short));
			return;
		}

		// Lightness picks the octave. The thesis used three hard classes, which
		// makes a voice jump an octave when a patch sits on a threshold. This
		// cross-fades between the octaves: three bell curves, one per octave.
		const float centre = current.octave;
		float o0 = (float)exp(-((-1-centre)*(-1-centre))/0.4f);
		float o1 = (float)exp(-(centre*centre)/0.4f);
		float o2 = (float)exp(-((1-centre)*(1-centre))/0.4f);
		const float octaveSum = o0+o1+o2;
		o0 /= octaveSum;
		o1 /= octaveSum;
		o2 /= octaveSum;
		float amps[NUM_PARTIALS];
		for(int n=0; n<NUM_NOTES; n++){
			amps[n*3]   = current.note[n]*o0;
			amps[n*3+1] = current.note[n]*o1;
			amps[n*3+2] = current.note[n]*o2;
		}

		const float noise = current.noise;
		const float cutoff = current.cutoff<SAMPLE_RATE*0.45f ? current.cutoff : SAMPLE_RATE*0.45f;
		const float alpha = 1.f - (float)exp((-2*M_PI*cutoff)/SAMPLE_RATE);
		const double pulseStep = current.pulseRate/SAMPLE_RATE;
		const float pulseDepth = current.pulseDepth;
		float l1 = lowpass1;
		float l2 = lowpass2;

		for(int i=0; i<frames; i++){
			float sample = 0.f;
			for(int q=0; q<NUM_PARTIALS; q++){
				const float amp = amps[q];
				if(amp<0.004f)
					continue;
				const double at = phase[q]*TABLE_SIZE;
				const int index = (int)at;
				sample += amp*(table[index] + (table[index+1]-table[index])*(float)(at-index));
				phase[q] += step[q];
				if(phase[q]>=1.0)
					phase[q] -= 1.0;
			}

			// Texture
			sample += noise*((float)(nextRandom(random)/2147483648.0) - 1.f);

			// Saturation. Two one-pole filters in a row: 12 dB per octave and
			// always stable. The state lives in the voice, so it carries over
			// to the next call.
			l1 += alpha*(sample-l1);
			l2 += alpha*(l1-l2);

			// Distance. A slow pulse far away, a fast one close by.
			pulsePhase += pulseStep;
			if(pulsePhase>=1.0)
				pulsePhase -= 1.0;
			const float pulse = 1.f - pulseDepth*(0.5f - 0.5f*(float)cos(2*M_PI*pulsePhase));
			const float gain = gain0 + ((gain1-gain0)*i)/frames;

			// tanh keeps a loud voice from wrapping around in 16 bit
			out[i] = (short)(32767.f*HEADROOM*(float)tanh(l2*gain*pulse));
		}

		lowpass1 = l1;
		lowpass2 = l2;
	}

}
