#include "grabber.h"

Grabber::Grabber(){
	//_CrtSetReportMode( _CRT_WARN, _CRTDBG_MODE_DEBUG );
	updateImage = false;
	keys = new char[256];
	oldkeys = new char[256];
	for (int x = 0; x < 256; x++){
		keys[x] = 0;
		oldkeys[x] = 0;
	}

	screenNo = 0;

	// Relevant images
	frameRGB = cv::Mat(480, 640, CV_8UC3);
	frameBGR = cv::Mat(480, 640, CV_8UC3);;
	frameD   = cv::Mat(480, 640, CV_32F);
	frameHSV = cv::Mat(480, 640, CV_8UC3);
	frameS   = cv::Mat(480, 640, CV_8U);

	// Control all the booleans
	newImages = false;
	converting = false;
	playing = false;

	// Control Program
	control.running = true;
	control.drawImage = true;
	control.music = false;
	control.verbose = false;

	// Control Features;
	control.color = true;
	control.saturation = true;
	control.texture = true;
	control.depth = true;

	control.screenshot = false;

	printf("Created Grabber, starting frame\n");
	boost::thread(&Grabber::updateFrame, this);


}

Grabber::~Grabber(){
	//	AC->destroySoundEngine();
	cv::destroyAllWindows();
}

void Grabber::run ()
{
	// Create the interface
	pcl::Grabber* interface = new pcl::OpenNIGrabber();

	// Connect rgbd callback
	boost::function<void (const boost::shared_ptr<openni_wrapper::Image>&, const boost::shared_ptr<openni_wrapper::DepthImage>&, float constant)> rgbd =\
		boost::bind (&Grabber::rgbd_cb_, this, _1,_2,_3);
	boost::signals2::connection c = interface->registerCallback (rgbd);

	// Start the interface
	Sleep(500);
	printf("Starting Interface\n");
	interface->start();
	printf("Started Interface\n");
	while(!newImages){
		Sleep(10);
	}
	printf("There is an incoming image\n");

	// Connect keyListener callback
	boost::thread keyListen(&Grabber::keyListener, this);

	IplImage ipl_img;
	CvScalar color = CV_RGB(255, 0, 0);
	int num_segs;
	std::vector<ncmec::Segment> segs;
	ipl_img = frameBGR;
	ncmec::SuperPixel* sp = new  ncmec::SuperPixel(&ipl_img);
	const int* seg_map;
	seg_map = NULL;

	int drawing = 1;
	// Thread runs forever until stop
	while (control.running)
	{

		if(newImages){
			boost::progress_timer timer;
			converting = true;

			//frameBGR = cv::imread("C:\\Users\\Robrecht\\3DVITA\\3DVITA_src\\Segmentation\\malevich.jpg", CV_LOAD_IMAGE_COLOR);
			//cv::resize(frameBGR, frameBGR, cv::Size(640,480));

			// Calculate texturedness by comparing to local area
			cv::Mat edges;
			cv::Mat frameGrey, frameGreyBlur;
			cv::cvtColor(frameBGR, frameGrey, CV_BGR2GRAY);
			cv::blur(frameGrey, frameGreyBlur, cv::Size(9,9));
			// absdiff, because subtracting 8 bit images clips at 0 and that
			// threw away every pixel darker than its surroundings
			cv::absdiff(frameGrey, frameGreyBlur, edges);
			//	imshow("TEST", edges);
			//	cv::waitKey(33);
			frameGrey.release();
			frameGreyBlur.release();

			ipl_img = frameBGR;

			sp->updateImage(&ipl_img);	



			int clusters = 64;
			if(tmp_clusters>31)
				clusters = tmp_clusters;
			else
				clusters = 32;
			// The labels are stored in an 8 bit image further down
			clusters = std::min(clusters, 200);
			sp->SegmentNumber(clusters, m);
			segs = sp->segments();
			num_segs = sp->num_segments();

			seg_map = sp->segmentation_map();
			// Move segmentation map into a Mat structure
			for(int i=0; i<480*640; i++){
				frameS.data[i] = (uchar)std::min(seg_map[i], 255);
			}


			// Calculate mean HSV for each segment
			frameBGR.release();
			frameBGR = cv::Mat(480,640,CV_8UC3, cv::Scalar(0,0,0,0));

			int notes[12] = {30,32,33,35,37,39,40,42,44,45,47,49};

			std::vector<std::vector<int> > slices;
			slices.resize(20);

			int num_seg = sp->num_segments();
			const int used_segs = std::min(clusters, num_seg);

			// One pass over the frame collects everything that is needed per
			// super pixel: the hue histogram, the mean HSV, the mean texturedness
			// and the mean depth. This used to be three masked passes over the
			// full frame for every super pixel.
			cv::Mat histograms = cv::Mat::zeros(num_seg, audio::NUM_NOTES, CV_32F);
			std::vector<double> sumH(num_seg, 0.0);
			std::vector<double> sumS(num_seg, 0.0);
			std::vector<double> sumV(num_seg, 0.0);
			std::vector<double> sumTex(num_seg, 0.0);
			std::vector<double> sumDepth(num_seg, 0.0);
			std::vector<int> pixelCount(num_seg, 0);
			std::vector<int> depthCount(num_seg, 0);

			for(int row=0; row<480; row++){
				const cv::Vec3b* hsvRow = frameHSV.ptr<cv::Vec3b>(row);
				const uchar* segRow = frameS.ptr<uchar>(row);
				const uchar* texRow = edges.ptr<uchar>(row);
				const float* depthRow = frameD.ptr<float>(row);
				for(int col=0; col<640; col++){
					const int segNo = segRow[col];
					if(segNo >= num_seg)
						continue;

					pixelCount[segNo]++;
					sumH[segNo] += hsvRow[col][0];
					sumS[segNo] += hsvRow[col][1];
					sumV[segNo] += hsvRow[col][2];
					sumTex[segNo] += texRow[col];

					// Depth is in metres, 0 means the Kinect has no measurement
					const float d = depthRow[col];
					if(d==d && d>=0.3f){
						sumDepth[segNo] += d;
						depthCount[segNo]++;
					}

					// OpenCV stores 8 bit hue as degrees/2 (0..179). This used to
					// be scaled as if it ran to 255, which squeezed all hues into
					// 0..253 degrees: blue landed between green and blue, and
					// nothing ever reached pink.
					const float x = hsvRow[col][0] * 2.f;
					float* hist = histograms.ptr<float>(segNo);
					if(x<11 || x>355){
						// RED G4
						hist[0]++;
					}else if(x<51){
						float alpha = 1-((x-11)/(50.f-11.f));
						hist[0] += alpha;
						hist[1] += (1-alpha);
					}else if(x<61){
						// Yellow Bb4
						hist[1]++;
					}else if(x<81){
						float alpha = 1-((x-61)/(80.f-61.f));
						hist[1] += alpha;
						hist[2] += (1-alpha);
					}else if(x<141){
						// Green C5
						hist[2]++;
					}else if(x<221){
						float alpha = 1-((x-141)/(220.f-141.f));
						hist[2] += alpha;
						hist[3] += (1-alpha);
					}else if(x<241){
						// Blue D#5
						hist[3]++;
					}else if(x<331){
						float alpha = 1-((x-241)/(330.f-241.f));
						hist[3] += alpha;
						hist[4] += (1-alpha);
					}else if(x<346){
						// Pink F5
						hist[4]++;
					}else{
						float alpha = 1-((x-346)/(355.f-346.f));
						hist[4] += alpha;
						hist[0] += (1-alpha);
					}
				}
			}

			// Paint every super pixel in its mean colour, for the display
			std::vector<cv::Vec3b> meanHSV(num_seg, cv::Vec3b(0,0,0));
			for(int i=0; i<used_segs; i++){
				if(pixelCount[i]>0){
					meanHSV[i] = cv::Vec3b(
						cv::saturate_cast<uchar>(sumH[i]/pixelCount[i]),
						cv::saturate_cast<uchar>(sumS[i]/pixelCount[i]),
						cv::saturate_cast<uchar>(sumV[i]/pixelCount[i]));
				}
			}
			for(int row=0; row<480; row++){
				cv::Vec3b* outRow = frameBGR.ptr<cv::Vec3b>(row);
				const uchar* segRow = frameS.ptr<uchar>(row);
				for(int col=0; col<640; col++){
					if(segRow[col] < used_segs)
						outRow[col] = meanHSV[segRow[col]];
				}
			}

			for(int i=0; i<used_segs; i++){
				if(pixelCount[i]==0)
					continue;
				const float saturation = (float)(sumS[i]/pixelCount[i]);
				const float value      = (float)(sumV[i]/pixelCount[i]);
				const float texture    = (float)(sumTex[i]/pixelCount[i]);

				// Create Sound
				float depth = depthCount[i]>0 ? (float)(sumDepth[i]/depthCount[i]) : 0.f;
				if(!control.depth)
					depth = 2.f+ (sqrt( (pow(segs[i].center.x-320.f, 2) + pow(segs[i].center.y-240.f,2)))/100.f);
				if(depth<0.3 || depth!=depth)
					continue;
				depth = std::min(std::max(depth, 0.5f), 8.0f);

				// Position relative to the listener, who looks down -z with +x to
				// the right and +y up. The pixel position has to be taken from the
				// centre of the image. Without that the middle of the image ended
				// up about 31 degrees to the right, and with +depth on z every
				// sound was behind the listener.
				float location[3] = {
					 (segs[i].center.x-320.f)*depth*constant_c,
					-(segs[i].center.y-240.f)*depth*constant_c,
					-depth};

				audio::audioParams params;
				// Three classes: dark, medium, light. This used to be (int)(v*2),
				// which only gave "light" for a value of exactly 255.
				const int lightness = std::min(2, (int)((value/255.f)*3));
				float brightness = 1.0f;
				if(lightness==0)
					brightness = 0.5f;
				else if(lightness==2)
					brightness = 2.0f;
				params.brightness = brightness;
				histograms.row(i).copyTo(params.freqMat);
				params.dampThres = saturation/255;
				params.texture = texture/50.f;
				params.attack	= 0.05;
				params.decay	= 0.4;
				params.release	= 0.45;
				params.sustain	= 0.9;

				slices[std::min(19, (int)(depth*2))].push_back(AE.sounds.size());
				AE.createSound(params, location);
			}
			if(control.verbose)
				printf("playing sounds\n");

			cv::cvtColor(frameBGR, frameBGR, CV_HSV2BGR);

			// While playing sounds, wait
			while(playing && control.running){
				Sleep(10);
			}
			//boost::progress_timer timer2;
			// Copy image, slices, sounds, segments into player
			tmpFrame = frameBGR.clone();

			std::vector<std::vector<int> > tmpSlices;
			tmpSlices.resize(slices.size());
			for(int i = 0; i<slices.size(); i++)
				for(int j = 0; j<slices[i].size(); j++)
					tmpSlices[i].push_back(slices[i][j]);

			std::vector<cv::Point> tmpCenters;
			for(int i=0; i<segs.size(); i++)
				tmpCenters.push_back(cv::Point(segs[i].center.x, segs[i].center.y));

			// Hand the sounds over to the player. They used to be copied
			// sample by sample into a second set of sources and buffers.
			std::vector<audio::audioObject> tmpSounds;
			tmpSounds.swap(AE.sounds);

			updateImage = true;
			boost::thread(&Grabber::playSounds, this, tmpSlices, tmpSounds, tmpCenters, sp->num_segments());

			slices.clear();
			converting=false;
			newImages=false;		
			cv::waitKey(1);

		}
		segs.clear();
	}

	delete sp;
	interface->stop ();
}

void Grabber::updateFrame(){
	printf("Starting Frame Display");
	cv::namedWindow("Input", CV_WINDOW_NORMAL | CV_WINDOW_KEEPRATIO);
	// Create Trackbars
	char TrackbarName[50];
	char TrackbarName2[50];
	sprintf( TrackbarName, "M: %d", 100 );
	m = 20;
	cv::createTrackbar( TrackbarName, "Input", &m, 200 );
	tmp_clusters=64;
	sprintf( TrackbarName2, "C: %d", 256 );
	cv::createTrackbar( TrackbarName2, "Input", &tmp_clusters, 512 );

	while(true){
		if(updateImage){
			cv::imshow("Input", tmpFrame);
			updateImage=false;
		}
		cv::waitKey(110);
	}

}

void Grabber::playSounds(std::vector<std::vector<int> > tmpSlices, std::vector<audio::audioObject> tmpSounds, std::vector<cv::Point> tmpCenters, int numSeg){
	playing = true;
	printf("Playing %i sounds over %i slices for %f ms\n", tmpSounds.size(), tmpSlices.size(), (float)(1000/(float)(tmpSlices.size())));
	for(int j=0; j<tmpSlices.size(); j++){
		for(int k =0; k<tmpSlices[j].size(); k++){
			int i = tmpSlices[j][k];
			cv::circle(tmpFrame, tmpCenters[i], (int)ceil(12.f-(std::min(10.f, tmpSounds[i].location[2]))), cv::Scalar( 0, 0, 255 ), -1 , 8);
			alSourcePlay( tmpSounds[i].source );
			if(control.music){
				if(control.drawImage)
					updateImage = true;
				cv::waitKey(250);
			}
		}
		//if(control.drawImage)

		updateImage=true;
		// 20 slices, near to far, in half a second
		cv::waitKey(25);
		tmpSlices[j].clear();
	}
	// Let the last sounds ring out (they are 0.45 s long) before deleting them
	cv::waitKey(450);

	tmpSlices.clear();
	for(int i = 0; i<tmpSounds.size(); i++){
		alDeleteSources( 1, &tmpSounds[i].source );
		alDeleteBuffers( 1, &tmpSounds[i].buffer );
		delete [] tmpSounds[i].data;
	}
	//tmpFrame.release();
	tmpSounds.clear();
	tmpCenters.clear();
	playing = false;
}

void Grabber::rgbd_cb_ ( const boost::shared_ptr<openni_wrapper::Image> &image_in, 
	const boost::shared_ptr<openni_wrapper::DepthImage> &depth_in, float constant_in) 
{
	constant_c = constant_in;
	// Retrieve color image
	image_in->fillRGB(frameRGB.cols, frameRGB.rows, frameRGB.data, frameRGB.step);
	// Retrieve depth image
	depth_in->fillDepthImage(frameD.cols, frameD.rows, (float*) frameD.data, frameD.step);

	if(!converting && control.running){
		//cv::blur(frameRGB, frameRGB, cv::Size(5,5));
		cv::cvtColor(frameRGB, frameBGR, CV_RGB2BGR);	
		cv::cvtColor(frameRGB, frameHSV, CV_RGB2HSV);


		// frameD stays in metres, 0 means no measurement. It used to be
		// overwritten with 1-(d/20) for the filter, and that 0..1 image was
		// then used as the distance of every sound.
		cv::patchNaNs(frameD, 0.0);
		cv::Mat tmpD = frameD.clone();
		// sigmaColor is in metres now: smooth within 10 cm, keep depth edges
		cv::bilateralFilter(tmpD, frameD, 5, 0.1, 5.0);

		newImages = true;

	}

	if(control.screenshot){
		printf("Take ScreenShot\n");

		// RGB Image
		cv::Mat frameSave;
		cv::cvtColor(frameRGB, frameSave, CV_RGB2BGR);
		std::ostringstream oss; 
		oss << "C:/Users/Robrecht/3DVITA/3DVITA_src/Segmentation/user/image_" << screenNo << "_RGB.png";
		imwrite(oss.str(), frameSave);
		frameSave.release();

		// Depth Image
		std::ostringstream oss2; 
		oss2 << "C:/Users/Robrecht/3DVITA/3DVITA_src/Segmentation/user/image_" << screenNo << "_D.png";
		cv::Mat frameDSave;
		// 0..8 m mapped to 0..255
		frameD.convertTo(frameDSave, CV_8U, 255.0/8.0);
		imwrite(oss2.str(), frameDSave);
		frameDSave.release();

		screenNo++;
		control.screenshot = false;
		if(screenNo==30)
			control.running = false;

	}
	Sleep(33);
}

int main ()
{

	Grabber v;
	v.run ();

	//_CrtDumpMemoryLeaks();
	return (0);
	//int tst;
	//std::cin >> tst;

	//audio::audioParams params;
	//params.freq = 440.f;
	//params.attack = 0.1;
	//params.decay = 0.1;
	//params.release = 0.1;
	//params.sustain = 0.1;
	//params.texture = 0.1;
	//params.dampThres = 0.5;
	//params.overtone_amps.push_back(0.9);
	//params.overtone_amps.push_back(0.3);
	//params.overtone_amps.push_back(0.9);
	//params.overtone_amps.push_back(0.3);

	///* Hue Names: http://www.procato.com/rgb+index/
	// *   0 = Red		392
	// *  30 = Orange	440
	// *  60 = Yellow	466.16
	// * 120 = Green	523.25
	// * 180 = Cyan		554.37
	// * 240 = Blue		587.33
	// * 300 = Magenta	698.46
	// * 360 = Red
	// * Frequency adjusted to scale based on A4=440.f
	// */
	//std::map<int, int> colorBins;
	//

	//for(int i =0; i<tst; i++)
	//		AE.createSound(params);
	//AE.playSounds();
}