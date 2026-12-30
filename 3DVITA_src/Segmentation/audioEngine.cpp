#include "audioEngine.h"
#include <algorithm>

namespace audio{

	audioEngine::audioEngine(){
		/* initialize OpenAL context, asking for 44.1kHz to match HRIR data */
		ALCint contextAttr[] = {ALC_FREQUENCY, SAMPLE_RATE, 0};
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

		// One source per voice, as many as the device hands out
		std::vector<short> silence(CHUNK, 0);
		alGetError();
		for(int v=0; v<MAX_VOICES; v++){
			ALuint source;
			alGenSources( 1, &source );
			if(alGetError()!=AL_NO_ERROR)
				break;
			alSourcef(  source, AL_PITCH, 1. );
			alSourcef(  source, AL_GAIN, 1. );
			alSource3f( source, AL_POSITION, 0., 0., -2. );
			alSource3f( source, AL_VELOCITY, 0., 0., 0. );
			alSourcei(  source, AL_LOOPING, AL_FALSE );
			// Further away is quieter, but not as steep as in open air.
			// Otherwise the far wall of a room is gone.
			alSourcef(  source, AL_REFERENCE_DISTANCE, 1. );
			alSourcef(  source, AL_ROLLOFF_FACTOR, 0.6f );
			alSourcef(  source, AL_MAX_DISTANCE, 20. );

			for(int b=0; b<QUEUED; b++){
				ALuint buffer;
				alGenBuffers( 1, &buffer );
				alBufferData( buffer, AL_FORMAT_MONO16, &silence[0], CHUNK*sizeof(short), SAMPLE_RATE );
				alSourceQueueBuffers( source, 1, &buffer );
				buffers.push_back(buffer);
			}
			sources.push_back(source);
		}
		std::cout << "Voices: " << sources.size() << std::endl;

		voices.resize(sources.size());
		for(size_t v=0; v<voices.size(); v++)
			voices[v].init((unsigned int)v+1);
		// Nothing plays until the first frame asks for it
		parked.assign(sources.size(), true);
		targets.assign(sources.size(), VoiceParams());
		wanted = 0;

		running = true;
		thread = boost::thread(&audioEngine::run, this);
	}

	audioEngine::~audioEngine(){
		stop();
		for(size_t v=0; v<sources.size(); v++){
			alSourceStop( sources[v] );
			alDeleteSources( 1, &sources[v] );
		}
		if(!buffers.empty())
			alDeleteBuffers( (ALsizei)buffers.size(), &buffers[0] );
		alcMakeContextCurrent( NULL );
		alcDestroyContext( context );
		alcCloseDevice( device );
	}

	void audioEngine::stop(){
		if(!running)
			return;
		running = false;
		thread.join();
	}

	void audioEngine::setVoices(const std::vector<VoiceParams>& params){
		boost::mutex::scoped_lock lock(mutex);
		const int count = std::min((int)params.size(), (int)targets.size());
		for(int v=0; v<count; v++)
			targets[v] = params[v];
		// A voice without a super pixel keeps its place and fades out
		for(int v=count; v<(int)targets.size(); v++)
			targets[v].gain = 0.f;
		wanted = count;
	}

	// The audio thread. It tops up the buffers of every voice and moves the
	// sources to where their super pixels are.
	void audioEngine::run(){
		std::vector<short> chunk(CHUNK);
		std::vector<VoiceParams> local;
		int active = 0;

		while(running){
			{
				boost::mutex::scoped_lock lock(mutex);
				local = targets;
				active = wanted;
			}

			for(int v=0; v<(int)voices.size(); v++){
				voices[v].setTarget(local[v]);

				// A voice that is not in use and has faded out does not have
				// to be mixed at all.
				if(v>=active && voices[v].silent()){
					if(!parked[v]){
						alSourceStop( sources[v] );
						parked[v] = true;
					}
					continue;
				}
				parked[v] = false;

				// A stopped source reports all its buffers as processed, so
				// this also restarts a parked voice.
				ALint processed = 0;
				alGetSourcei( sources[v], AL_BUFFERS_PROCESSED, &processed );
				while(processed-- > 0){
					ALuint buffer;
					alSourceUnqueueBuffers( sources[v], 1, &buffer );
					voices[v].render(&chunk[0], CHUNK);
					alBufferData( buffer, AL_FORMAT_MONO16, &chunk[0], CHUNK*sizeof(short), SAMPLE_RATE );
					alSourceQueueBuffers( sources[v], 1, &buffer );
				}

				const float* position = voices[v].position();
				alSource3f( sources[v], AL_POSITION, position[0], position[1], position[2] );

				// Not playing means it is new, or it ran dry because this
				// thread was held up.
				ALint state = 0;
				alGetSourcei( sources[v], AL_SOURCE_STATE, &state );
				if(state!=AL_PLAYING)
					alSourcePlay( sources[v] );
			}

			boost::this_thread::sleep(boost::posix_time::milliseconds(5));
		}
	}

}