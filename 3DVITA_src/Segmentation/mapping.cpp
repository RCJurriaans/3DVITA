#include "mapping.h"

#include <math.h>
#include <algorithm>

namespace audio{

	static float clamp01(float v){
		return v<0.f ? 0.f : (v>1.f ? 1.f : v);
	}

	static float smoothstep(float lo, float hi, float v){
		const float t = clamp01((v-lo)/(hi-lo));
		return t*t*(3.f-2.f*t);
	}

	PatchFeatures::PatchFeatures(){
		count = 0;
		x = 0.f;
		y = 0.f;
		for(int n=0; n<NUM_NOTES; n++)
			hist[n] = 0.f;
		L = 0.f;
		A = 0.f;
		B = 0.f;
		chroma = 0.f;
		saturation = 0.f;
		texture = 0.f;
		depth = 0.f;
	}

	MapOptions::MapOptions(){
		width = 640;
		height = 480;
		invFocal = 1.f/525.f;
		floor = 0.15f;
		fovea = 0.5f;
		pulse = 0.3f;
		flatDepth = 2.f;
		noteThreshold = 0.15f;
	}

	void Mapper::map(const std::vector<PatchFeatures>& patches, const MapOptions& opts, std::vector<VoiceParams>& out){
		const int K = (int)patches.size();
		out.assign(K, VoiceParams());
		if(K==0)
			return;

		if((int)change.size()!=K){
			prevL.assign(K, 0.f);
			prevA.assign(K, 0.f);
			prevB.assign(K, 0.f);
			change.assign(K, 0.f);
			seen.assign(K, false);
		}

		// The average colour of the whole view. A patch that looks like
		// everything else is background, a patch that differs from it stands
		// out.
		double total = 0., meanL = 0., meanA = 0., meanB = 0.;
		for(int k=0; k<K; k++){
			total += patches[k].count;
			meanL += patches[k].L*patches[k].count;
			meanA += patches[k].A*patches[k].count;
			meanB += patches[k].B*patches[k].count;
		}
		if(total>0.){
			meanL /= total;
			meanA /= total;
			meanB /= total;
		}
		const float expected = (float)(total/K);
		const float corner = sqrt(opts.width*0.5f*opts.width*0.5f + opts.height*0.5f*opts.height*0.5f);
		// Gain of a voice at full salience. More voices, quieter each.
		const float level = 3.f/sqrt((float)K);

		for(int k=0; k<K; k++){
			const PatchFeatures& f = patches[k];
			VoiceParams& p = out[k];
			p.position[2] = -opts.flatDepth;
			if(f.count==0){
				seen[k] = false;
				change[k] = 0.f;
				continue;
			}

			// Hue -> notes. Small votes are dropped, so a patch plays its one
			// or two dominant colours and not a blur of all five.
			float votes = 0.f;
			for(int n=0; n<NUM_NOTES; n++)
				votes += f.hist[n];
			float kept = 0.f;
			for(int n=0; n<NUM_NOTES; n++){
				const float share = votes>0.f ? f.hist[n]/votes : 0.f;
				p.note[n] = std::max(0.f, share-opts.noteThreshold);
				kept += p.note[n];
			}
			// Grey, white and black have no hue. They get no notes, only noise.
			const float tonal = smoothstep(0.04f, 0.3f, f.chroma);
			for(int n=0; n<NUM_NOTES; n++)
				p.note[n] = kept>0.f ? (p.note[n]/kept)*tonal : 0.f;

			// Lightness -> octave, continuous. The synth cross-fades.
			p.octave = std::max(-1.f, std::min(1.f, (f.L/100.f-0.5f)*2.4f));

			// Saturation -> low-pass. Saturated is open and bright, washed out
			// is damped. 200 Hz to about 9 kHz, on a log scale.
			p.cutoff = 200.f*pow(2.f, 5.5f*clamp01(f.saturation));

			// Texture -> noise
			p.noise = clamp01(f.texture/15.f)*0.8f + (1.f-tonal)*0.08f;

			// What is changing. Fast to rise, slow to fall.
			float delta = 0.f;
			if(seen[k]){
				const float cl = f.L-prevL[k];
				const float ca = f.A-prevA[k];
				const float cb = f.B-prevB[k];
				delta = sqrt(cl*cl + ca*ca + cb*cb);
			}
			change[k] = std::max(delta, change[k]*0.85f);
			prevL[k] = f.L;
			prevA[k] = f.A;
			prevB[k] = f.B;
			seen[k] = true;

			// Loudness. A steady patch that looks like the rest of the view
			// fades to the floor, the way a sense adapts. Difference and change
			// bring it back.
			const float dl = f.L-(float)meanL;
			const float da = f.A-(float)meanA;
			const float db = f.B-(float)meanB;
			const float standsOut = clamp01(sqrt(dl*dl + da*da + db*db)/40.f);
			const float changing = clamp01(change[k]/12.f);
			const float salience = std::max(standsOut, changing);
			const float rx = f.x-opts.width*0.5f;
			const float ry = f.y-opts.height*0.5f;
			const float r = sqrt(rx*rx + ry*ry)/corner;
			const float fovea = 1.f - opts.fovea*r*r;
			// Bigger patches are a bit louder, but a small object is never
			// punished for being small.
			const float area = sqrt(std::max(1.f, std::min(2.f, f.count/expected)));
			p.gain = level*(opts.floor + (1.f-opts.floor)*salience)*fovea*area;

			// Depth -> a pulse that speeds up as things get closer
			const bool hasDepth = f.depth>0.f;
			const float depth = hasDepth ? std::max(NEAR_METRES, std::min(FAR_METRES, f.depth)) : opts.flatDepth;
			if(hasDepth){
				const float nearness = (1.f/depth - 1.f/FAR_METRES)/(1.f/NEAR_METRES - 1.f/FAR_METRES);
				p.pulseRate = 1.f + 7.f*nearness;
				p.pulseDepth = opts.pulse;
			}

			// Position relative to the listener, who looks down -z with +x to
			// the right and +y up. The pixel position is taken from the centre
			// of the image.
			p.position[0] =  rx*depth*opts.invFocal;
			p.position[1] = -ry*depth*opts.invFocal;
			p.position[2] = -depth;
		}
	}

}
