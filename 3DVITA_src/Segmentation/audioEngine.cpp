#include "audioEngine.h"
#include <algorithm>

namespace audio{

	audioEngine::audioEngine(){
		/* initialize OpenAL context, asking for 44.1kHz to match HRIR data */
		ALCint contextAttr[] = {ALC_FREQUENCY, 44100, 0};
		device = alcOpenDevice( NULL );
		context = alcCreateContext( device, contextAttr );
		alcMakeContextCurrent( context );

		const char *defname = alcGetString(NULL, ALC_DEFAULT_DEVICE_SPECIFIER);
		std::cout << "Default device: " << defname << std::endl;

		/* listener at origin, facing down -z (ears at 20cm below camera) */
		alListener3f( AL_POSITION, 0.0f, -0.2f, 0.0f );
		alListener3f( AL_VELOCITY, 0., 0., 0. );
		float ori[6] = {0., 0., -1. , 0., 1., 0.};
		alListenerfv( AL_ORIENTATION, ori);

		scratch.resize(44100);
	}

	audioEngine::~audioEngine(){
		alcDestroyContext( context );
		alcCloseDevice( device );
	}

	// Table 4.2 of the thesis: red G4, yellow Bb4, green C5, blue D#5, pink F5.
	// The old table had six entries with an A4 in second place, while the
	// histogram only fills five bins. Yellow, green and blue each played the
	// note of their neighbour.
	static const float NOTE_FREQ[NUM_NOTES] = {392.00f, 466.16f, 523.25f, 622.25f, 698.46f};
	static const int   SAMPLES   = 44100;
	static const float SAMPLERATE = 44100.f;

	void audioEngine::createSound(const audioParams& params, float loc[3]){
		audioObject tmp;
		tmp.data = NULL;
		tmp.location[0] = loc[0];
		tmp.location[1] = loc[1];
		tmp.location[2] = loc[2];

		const float amplitude = 9000.f;

		// Normalise the hue histogram, drop every colour that covers less than
		// a quarter of the super pixel and scale so the strongest note is 1
		float weight[NUM_NOTES];
		float total = 0.f;
		for(int n=0; n<NUM_NOTES; n++){
			weight[n] = params.freqMat.at<float>(0,n);
			total += weight[n];
		}
		float maxWeight = 0.f;
		for(int n=0; n<NUM_NOTES; n++){
			weight[n] = total>0.f ? weight[n]/total : 0.f;
			if(weight[n]<=0.25f)
				weight[n] = 0.f;
			maxWeight = std::max(maxWeight, weight[n]);
		}
		// Five colours at 20% each leaves nothing over the threshold. That used
		// to divide by zero.
		for(int n=0; n<NUM_NOTES; n++)
			weight[n] = maxWeight>0.f ? weight[n]/maxWeight : 0.f;

		// Everything that does not change per sample
		float step[NUM_NOTES];
		for(int n=0; n<NUM_NOTES; n++)
			step[n] = (2*M_PI*(params.brightness*NOTE_FREQ[n]))/SAMPLERATE;

		const float RC = ((1-params.dampThres)*150)/SAMPLERATE;
		const float dt = 1/SAMPLERATE;
		const float alpha = dt/(RC+dt);

		const float attackEnd  = SAMPLERATE*params.attack;
		const float decayEnd   = SAMPLERATE*params.decay;
		const float releaseEnd = SAMPLERATE*params.release;
		// After the release the sound is silent, so there is nothing to compute
		const int audible = std::min(SAMPLES, (int)releaseEnd);

		short* data = &scratch[0];
		float filtered = 0.f;
		for(int i=0; i<audible; i++){
			// Additive synthesis, only for the notes that are in the chord
			float sample = 0.f;
			for(int n=0; n<NUM_NOTES; n++){
				if(weight[n]>0.f)
					sample += (weight[n]*amplitude) * sin(step[n]*(float)i);
			}

			// Textured
			sample += params.texture * ((float)(rand()%10000)-5000.f);

			// Low Pass Filter. It keeps its own state now. It used to read the
			// previous output sample, which already had the envelope applied.
			filtered = (i==0) ? sample : alpha*sample + (1-alpha)*filtered;

			// ADRS. Each part runs over its own length, so the release really
			// ends at zero. It used to stop at 71% of the sustain level and
			// then cut to silence, which is a click at the end of every sound.
			float ADRS;
			if(i<attackEnd){
				const float t = (attackEnd-i)/attackEnd;
				ADRS = 1 - t*t;
			}
			else if(i<decayEnd){
				const float t = (decayEnd-i)/(decayEnd-attackEnd);
				ADRS = params.sustain + (1-params.sustain)*t*t;
			}
			else{
				const float t = (releaseEnd-i)/(releaseEnd-decayEnd);
				ADRS = params.sustain*t*t;
			}

			// Several notes plus noise can go past 16 bit, which wraps around
			const float out = std::max(-32767.f, std::min(32767.f, filtered*ADRS));
			data[i] = (short)out;
		}
		for(int i=audible; i<SAMPLES; i++)
			data[i] = 0;

		// Create a source	
		alGenSources( 1, &tmp.source );
		alSourcef(  tmp.source, AL_PITCH, 1. );
		alSourcef(  tmp.source, AL_GAIN, 1. );
		alSource3f( tmp.source, AL_POSITION, tmp.location[0], tmp.location[1], tmp.location[2] );
		alSource3f( tmp.source, AL_VELOCITY, 0.,0.,0. );
		alSourcei(  tmp.source, AL_LOOPING, AL_FALSE );

		// alBufferData copies the samples, so the scratch buffer can be reused
		alGenBuffers( 1, &tmp.buffer );
		alBufferData( tmp.buffer, AL_FORMAT_MONO16, data, SAMPLES*sizeof(short), 44100 );
		alSourcei( tmp.source, AL_BUFFER,  tmp.buffer );	
		sounds.push_back(tmp);
	}

	void audioEngine::playSounds(){
		std::vector<audioObject>::iterator it = sounds.begin();
		for( ; it!=sounds.end(); it++){
			alSourcePlay( it->source );
		}
		cv::waitKey(330);
		sounds.clear();
	}











}