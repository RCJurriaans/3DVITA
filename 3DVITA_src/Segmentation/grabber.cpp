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

	// Turns what a super pixel looks like into what its voice sounds like
	audio::Mapper mapper;
	std::vector<audio::VoiceParams> voiceParams;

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
			// Tracked: a super pixel keeps its number from frame to frame, so
			// its voice keeps following the same patch of the scene
			sp->SegmentTracked(clusters, std::max(1, m));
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

			const int num_seg = sp->num_segments();

			// One pass over the frame collects everything that is needed per
			// super pixel: the hue histogram, the mean HSV, the mean texturedness
			// and the mean depth.
			std::vector<audio::PatchFeatures> patches(num_seg);
			std::vector<double> sumH(num_seg, 0.0);
			std::vector<double> sumS(num_seg, 0.0);
			std::vector<double> sumV(num_seg, 0.0);
			std::vector<double> sumChroma(num_seg, 0.0);
			std::vector<double> sumTex(num_seg, 0.0);
			std::vector<double> sumInvDepth(num_seg, 0.0);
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

					// How much colour there is in this pixel, 0..1. A grey pixel
					// still has a hue, but it means nothing, so the hue votes
					// are weighted with this.
					const float chroma = (hsvRow[col][1]*hsvRow[col][2])/65025.f;

					pixelCount[segNo]++;
					sumH[segNo] += hsvRow[col][0];
					sumS[segNo] += hsvRow[col][1];
					sumV[segNo] += hsvRow[col][2];
					sumChroma[segNo] += chroma;
					sumTex[segNo] += texRow[col];

					// Depth is in metres, 0 means the Kinect has no measurement.
					// Averaged as 1/d, so the near part of a patch counts most.
					const float d = depthRow[col];
					if(d==d && d>=0.3f){
						sumInvDepth[segNo] += 1.0/d;
						depthCount[segNo]++;
					}

					// OpenCV stores 8 bit hue as degrees/2 (0..179)
					const float x = hsvRow[col][0] * 2.f;
					float* hist = patches[segNo].hist;
					if(x<11 || x>355){
						// RED G4
						hist[0] += chroma;
					}else if(x<51){
						float alpha = 1-((x-11)/(50.f-11.f));
						hist[0] += chroma*alpha;
						hist[1] += chroma*(1-alpha);
					}else if(x<61){
						// Yellow Bb4
						hist[1] += chroma;
					}else if(x<81){
						float alpha = 1-((x-61)/(80.f-61.f));
						hist[1] += chroma*alpha;
						hist[2] += chroma*(1-alpha);
					}else if(x<141){
						// Green C5
						hist[2] += chroma;
					}else if(x<221){
						float alpha = 1-((x-141)/(220.f-141.f));
						hist[2] += chroma*alpha;
						hist[3] += chroma*(1-alpha);
					}else if(x<241){
						// Blue D#5
						hist[3] += chroma;
					}else if(x<331){
						float alpha = 1-((x-241)/(330.f-241.f));
						hist[3] += chroma*alpha;
						hist[4] += chroma*(1-alpha);
					}else if(x<346){
						// Pink F5
						hist[4] += chroma;
					}else{
						float alpha = 1-((x-346)/(355.f-346.f));
						hist[4] += chroma*alpha;
						hist[0] += chroma*(1-alpha);
					}
				}
			}

			// Paint every super pixel in its mean colour, for the display
			std::vector<cv::Vec3b> meanHSV(num_seg, cv::Vec3b(0,0,0));
			for(int i=0; i<num_seg; i++){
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
					if(segRow[col] < num_seg)
						outRow[col] = meanHSV[segRow[col]];
				}
			}

			// The sounds are no longer made here. Every super pixel has a voice
			// that keeps playing, and each frame only tells it what its patch
			// looks like now.
			for(int i=0; i<num_seg; i++){
				audio::PatchFeatures& patch = patches[i];
				patch.count = pixelCount[i];
				if(pixelCount[i]==0)
					continue;
				patch.x = (float)segs[i].center.x;
				patch.y = (float)segs[i].center.y;
				patch.L = sp->center_l(i);
				patch.A = sp->center_a(i);
				patch.B = sp->center_b(i);
				patch.chroma     = (float)(sumChroma[i]/pixelCount[i]);
				patch.saturation = (float)(sumS[i]/pixelCount[i])/255.f;
				patch.texture    = (float)(sumTex[i]/pixelCount[i]);
				// Without depth every patch sits at the same distance and
				// nothing pulses
				if(control.depth && depthCount[i]>0)
					patch.depth = (float)(depthCount[i]/sumInvDepth[i]);
			}

			audio::MapOptions mapOptions;
			mapOptions.width = 640;
			mapOptions.height = 480;
			mapOptions.invFocal = constant_c;
			mapper.map(patches, mapOptions, voiceParams);
			AE.setVoices(voiceParams);

			// Show it: the mean colours, and a dot per voice that grows with
			// its loudness
			cv::cvtColor(frameBGR, frameBGR, CV_HSV2BGR);
			for(int i=0; i<num_seg; i++){
				if(pixelCount[i]==0)
					continue;
				const int radius = 2 + (int)(10.f*std::min(1.f, voiceParams[i].gain*2.f));
				cv::circle(frameBGR, cv::Point(segs[i].center.x, segs[i].center.y), radius, cv::Scalar( 0, 0, 255 ), -1 , 8);
			}
			tmpFrame = frameBGR.clone();
			updateImage = true;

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