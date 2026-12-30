//
// This file implememnts all the functions of super pixel.
// The super pixel algorithum is quite like k-means clustering.
// We have three steps:
// 1. set initial clustering centers by:
//   A. providing the expected number of clusters(super pixels).
//   B. providing the expected size of super pixel.
// 2. iteratively dispatch pixels and move cluster centers.
// 3. post process the clustering results by enforce connectivity
//    of segmented areas.
//
#include "segmentation.h"
#include <float.h>
#include <algorithm>

namespace ncmec {
	// Two ways for using super pixel segmentation:
	// ============================================================================
	// A: segmentation by defining the expected number of clusters(super pixels).
	// Here, weight_m is a weighting parameter for the balance
	// ratio between color feature hint and position hint in clustering.
	// ============================================================================
	bool SuperPixel::SegmentNumber(const int& expected_seg_num,
		const float& weight_m) {
			int const kTotalPixelNum = width_ * height_;
			int expected_seg_size = cvRound(
				sqrt(static_cast<double>(kTotalPixelNum) / expected_seg_num));
			return SegmentSize(expected_seg_size, weight_m);
	}

	// ============================================================================
	// B: segmentation by defining the expected super pixel size (side length).
	// The super pixel is expected to be square, with the size of
	// "expected_seg_size x expected_seg_size".
	// ============================================================================
	bool SuperPixel::SegmentSize(const int& expected_seg_size,
		const float& weight_m) {
			//std::cout<< "SegmentSize" << std::endl;
			if ((!image_) ||
				(image_->nChannels != 3) ||
				(IPL_DEPTH_8U != image_->depth)) {
					//    LOG(ERROR) << "image_ loading error";
					return false;
			}
			// We do not allow too large super pixel.
			if (expected_seg_size > 100) {
				//LOG(ERROR) << "Too big super pixel size: " << expected_seg_size;
				std::cout << "Too big" << std::endl;
				return false;
			}

			// Step 0: initialization.
			int const kTotalPixelNum = width_ * height_;
			int* temp_segmentation_map = new int[kTotalPixelNum];

			delete [] segmentation_map_;
			segmentation_map_ = new int[kTotalPixelNum];
			delete [] l_values_;
			delete [] a_values_;
			delete [] b_values_;
			delete [] gradients_;
			l_values_ = new float[kTotalPixelNum];
			a_values_ = new float[kTotalPixelNum];
			b_values_ = new float[kTotalPixelNum];
			gradients_ = new float[kTotalPixelNum];
			for (int i = 0; i < kTotalPixelNum; ++i) {
				temp_segmentation_map[i] = -1;
				segmentation_map_[i] = -1;
				gradients_[i] = 0.0;
			}

			// Step 1: RGB to LAB.
			BGR2LAB();

			// Step 2: Set initial seeds.
			k_centers_l_.clear();
			k_centers_a_.clear();
			k_centers_b_.clear();
			k_centers_x_.clear();
			k_centers_y_.clear();
			DetectGradients();
			GetInitialCenters(expected_seg_size);

			// Step 3: Iteration for pixel clustering.
			ClusteringIteration(expected_seg_size, weight_m, temp_segmentation_map, 5);

			// Step 4: Post-processing to enforce connectivity.
			EnforceConnectivity(temp_segmentation_map, expected_seg_size);

			// Step 5: Cleaning.
			k_centers_l_.clear();
			k_centers_a_.clear();
			k_centers_b_.clear();
			k_centers_x_.clear();
			k_centers_y_.clear();

			delete [] temp_segmentation_map;
			temp_segmentation_map = NULL;

			// Step 6: Generate segmentation results.
			//segments_.clear();
			printf("%i: %i\n", num_segments_, segments_.size());
			for (int i = 0; i < num_segments_; ++i) {
				Segment temp;
				temp.center.x = 0;
				temp.center.y = 0;
				temp.pixel_num = 0;
				segments_.push_back(temp);
			}
			for (int row = 0; row < height_; ++row) {
				for (int col = 0; col < width_; ++col) {
					int pos = row * width_ + col;
					int index = segmentation_map_[pos];
					segments_[index].center.x += col;
					segments_[index].center.y += row;
					segments_[index].pixel_num += 1;
				}
			}
			for (int i = 0; i < num_segments_; ++i) {
				segments_[i].center.x = cvRound(static_cast<float>(segments_[i].center.x) /
					segments_[i].pixel_num);
				segments_[i].center.y = cvRound(static_cast<float>(segments_[i].center.y) /
					segments_[i].pixel_num);
				if (segments_[i].center.x >= width_)
					segments_[i].center.x = width_ -1;
				if (segments_[i].center.y >= height_)
					segments_[i].center.y = height_ -1;
			}

			return true;
	}

	// ============================================================================
	// C: segmentation of a video frame. Starts from the cluster centers of the
	// previous frame, so a segment keeps its index and one iteration is enough.
	// ============================================================================
	bool SuperPixel::SegmentTracked(const int& expected_seg_num,
		const float& weight_m) {
			if ((!image_) ||
				(image_->nChannels != 3) ||
				(IPL_DEPTH_8U != image_->depth)) {
					return false;
			}
			int const kTotalPixelNum = width_ * height_;
			int expected_seg_size = cvRound(
				sqrt(static_cast<double>(kTotalPixelNum) / expected_seg_num));
			if (expected_seg_size > 100 || expected_seg_size < 1) {
				return false;
			}

			int* temp_segmentation_map = new int[kTotalPixelNum];
			delete [] segmentation_map_;
			segmentation_map_ = new int[kTotalPixelNum];
			delete [] l_values_;
			delete [] a_values_;
			delete [] b_values_;
			delete [] gradients_;
			l_values_ = new float[kTotalPixelNum];
			a_values_ = new float[kTotalPixelNum];
			b_values_ = new float[kTotalPixelNum];
			gradients_ = new float[kTotalPixelNum];
			for (int i = 0; i < kTotalPixelNum; ++i) {
				temp_segmentation_map[i] = -1;
				gradients_[i] = 0.0;
			}

			BGR2LAB();

			// The grid this segment size gives. If the centers we still have
			// are not from that grid, start over.
			const int kGridSize = cvFloor(static_cast<double>(width_) / expected_seg_size) *
				cvFloor(static_cast<double>(height_) / expected_seg_size);
			const bool fresh = (static_cast<int>(k_centers_l_.size()) != kGridSize) ||
				(seed_x_.size() != k_centers_l_.size());
			if (fresh) {
				k_centers_l_.clear();
				k_centers_a_.clear();
				k_centers_b_.clear();
				k_centers_x_.clear();
				k_centers_y_.clear();
				DetectGradients();
				GetInitialCenters(expected_seg_size);
				seed_x_ = k_centers_x_;
				seed_y_ = k_centers_y_;
			}
			const int kSeedsNum = k_centers_l_.size();

			// A scene barely changes between two frames, so the centers of the
			// previous frame are almost right already.
			ClusteringIteration(expected_seg_size, weight_m, temp_segmentation_map,
				fresh ? 5 : 1);

			// The cluster index is the segment index. A pixel that was outside
			// the window of every center takes the label of the pixel before it.
			for (int i = 0; i < kTotalPixelNum; ++i) {
				int label = temp_segmentation_map[i];
				if (label < 0)
					label = (i > 0) ? segmentation_map_[i - 1] : 0;
				segmentation_map_[i] = label;
			}
			delete [] temp_segmentation_map;
			temp_segmentation_map = NULL;

			num_segments_ = kSeedsNum;
			Segment empty;
			empty.center.x = 0;
			empty.center.y = 0;
			empty.pixel_num = 0;
			segments_.assign(kSeedsNum, empty);
			for (int row = 0; row < height_; ++row) {
				for (int col = 0; col < width_; ++col) {
					int index = segmentation_map_[row * width_ + col];
					segments_[index].center.x += col;
					segments_[index].center.y += row;
					segments_[index].pixel_num += 1;
				}
			}
			const int kMaxDrift = 4 * expected_seg_size * expected_seg_size;
			for (int i = 0; i < kSeedsNum; ++i) {
				bool reseed = (segments_[i].pixel_num == 0);
				if (!reseed) {
					segments_[i].center.x = std::min(width_ - 1, cvRound(
						static_cast<float>(segments_[i].center.x) / segments_[i].pixel_num));
					segments_[i].center.y = std::min(height_ - 1, cvRound(
						static_cast<float>(segments_[i].center.y) / segments_[i].pixel_num));
					int dx = k_centers_x_[i] - seed_x_[i];
					int dy = k_centers_y_[i] - seed_y_[i];
					reseed = (dx * dx + dy * dy > kMaxDrift);
				} else {
					segments_[i].center.x = seed_x_[i];
					segments_[i].center.y = seed_y_[i];
				}
				// A center without pixels, or one that followed something more
				// than two segments away from its place, goes back to the grid.
				// Otherwise the centers end up in a heap after a while.
				if (reseed) {
					int pos = seed_y_[i] * width_ + seed_x_[i];
					k_centers_x_[i] = seed_x_[i];
					k_centers_y_[i] = seed_y_[i];
					k_centers_l_[i] = l_values_[pos];
					k_centers_a_[i] = a_values_[pos];
					k_centers_b_[i] = b_values_[pos];
				}
			}

			return true;
	}

	// ============================================================================
	// Testing function.
	// Draw the contours of segmented areas on image
	// ============================================================================
	void SuperPixel::DrawContours(const CvScalar& drawing_color, const std::string& save_path) {
		const int dx8[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
		const int dy8[8] = { 0, -1, -1, -1, 0, 1, 1,  1};
		IplImage* contour = cvCreateImage(cvSize(width_, height_),
			image_->depth, image_->nChannels);
		cvCopy(image_, contour);
		int step = contour->widthStep;
		uchar* data = reinterpret_cast<uchar*>(contour->imageData);
		int const kTotalPixelNum = width_ * height_;
		std::vector<bool> istaken(kTotalPixelNum, false);
		for (int row = 0; row < height_; ++row) {
			for (int col = 0; col < width_; ++col) {
				int diff = 0;
				int pos_a = row * width_ + col;
				for (int i = 0; i < 8; ++i) {
					int x = col + dx8[i];
					int y = row + dy8[i];
					if ((x >= 0 && x < width_) && (y >= 0 && y < height_)) {
						int pos_b = y * width_ + x;
						if ((false == istaken[pos_a]) &&
							(segmentation_map_[pos_a] != segmentation_map_[pos_b])) {
								++diff;
						}
					}
				}
				if (diff >= 2) {
					istaken[pos_a] = true;
					data[row * step + col * 3 + 0] = drawing_color.val[0];
					data[row * step + col * 3 + 1] = drawing_color.val[1];
					data[row * step + col * 3 + 2] = drawing_color.val[2];
				}
			}
		}
		cvSaveImage(save_path.c_str(), contour);
		cvReleaseImage(&contour);
	}

	void SuperPixel::DrawContours(const CvScalar& drawing_color) {
		const int dx8[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
		const int dy8[8] = { 0, -1, -1, -1, 0, 1, 1,  1};
		IplImage* contour = cvCreateImage(cvSize(width_, height_),
			image_->depth, image_->nChannels);
		cvCopy(image_, contour);
		int step = contour->widthStep;
		uchar* data = reinterpret_cast<uchar*>(contour->imageData);
		int const kTotalPixelNum = width_ * height_;
		std::vector<bool> istaken(kTotalPixelNum, false);
		for (int row = 0; row < height_; ++row) {
			for (int col = 0; col < width_; ++col) {
				int diff = 0;
				int pos_a = row * width_ + col;
				for (int i = 0; i < 8; ++i) {
					int x = col + dx8[i];
					int y = row + dy8[i];
					if ((x >= 0 && x < width_) && (y >= 0 && y < height_)) {
						int pos_b = y * width_ + x;
						if ((false == istaken[pos_a]) &&
							(segmentation_map_[pos_a] != segmentation_map_[pos_b])) {
								++diff;
						}
					}
				}
				if (diff >= 2) {
					istaken[pos_a] = true;
					data[row * step + col * 3 + 0] = drawing_color.val[0];
					data[row * step + col * 3 + 1] = drawing_color.val[1];
					data[row * step + col * 3 + 2] = drawing_color.val[2];
				}
			}
		}
		cvShowImage("input", contour );
		cvReleaseImage(&contour);
	}

	// ============================================================================
	// Convert the image color space from
	// BGR(OpenCv) to CIELAB.
	// Meanwhile, the 2-D image is vectorized into 1-D float arrays.
	// About RGB2LAB:
	// This transform is based on ITU-R Recommendation BT.709 using the D65
	// white point reference.
	// ============================================================================
	void SuperPixel::BGR2LAB() {
		int step = image_->widthStep;
		uchar* data = reinterpret_cast<uchar*>(image_->imageData);
		float epsilon = 0.008856;
		float kappa   = 903.3;
		float Xr = 0.950456;
		float Yr = 1.0;
		float Zr = 1.088754;
		// The sRGB curve only has 256 possible inputs, so look it up instead of
		// calling pow three times per pixel.
		static float gamma_lut[256];
		static bool gamma_lut_ready = false;
		if (!gamma_lut_ready) {
			for (int i = 0; i < 256; ++i) {
				float c = static_cast<float>(i) / 255.0;
				gamma_lut[i] = (c <= 0.04045) ? c / 12.92 : pow((c + 0.055) / 1.055, 2.4);
			}
			gamma_lut_ready = true;
		}
		for (int row = 0; row < height_; ++row) {
			for (int col = 0; col < width_; ++col) {
				// Step 1: RGB to XYZ conversion.
				float b = gamma_lut[data[row * step + col * 3 + 0]];
				float g = gamma_lut[data[row * step + col * 3 + 1]];
				float r = gamma_lut[data[row * step + col * 3 + 2]];
				float X = r * 0.4124564 + g * 0.3575761 + b * 0.1804375;
				float Y = r * 0.2126729 + g * 0.7151522 + b * 0.0721750;
				float Z = r * 0.0193339 + g * 0.1191920 + b * 0.9503041;

				// Step 2: XYZ to LAB conversion.
				float xr = X/Xr;
				float yr = Y/Yr;
				float zr = Z/Zr;
				float fx, fy, fz;
				if (xr > epsilon)
					fx = pow(xr, (float)(1.0 / 3.0));
				else
					fx = (kappa * xr + 16.0) / 116.0;
				if (yr > epsilon)
					fy = pow(yr, (float)(1.0 / 3.0));
				else
					fy = (kappa * yr + 16.0) / 116.0;
				if (zr > epsilon)
					fz = pow(zr, (float)(1.0 / 3.0));
				else
					fz = (kappa * zr + 16.0) / 116.0;
				// Add converted color to 1-D vectors.
				int pos = row * width_ + col;
				l_values_[pos] = 116.0 * fy - 16.0;
				a_values_[pos] = 500.0 * (fx - fy);
				b_values_[pos] = 200.0 * (fy - fz);
			}
		}
	}

	// ============================================================================
	// Detecte gradients in LAB space.
	// The gradients map is used for perturbing initial seed locations.
	// ============================================================================
	void SuperPixel::DetectGradients() {
		for (int row = 1; row < height_ - 1; ++row) {
			for (int col = 1; col < width_ - 1; ++col) {
				int i = row * width_ + col;
				float dx = (l_values_[i - 1] - l_values_[i + 1]) *
					(l_values_[i - 1] - l_values_[i + 1]) +
					(a_values_[i - 1] - a_values_[i + 1]) *
					(a_values_[i - 1] - a_values_[i + 1]) +
					(b_values_[i - 1] - b_values_[i + 1]) *
					(b_values_[i - 1] - b_values_[i + 1]);
				float dy = (l_values_[i - width_] - l_values_[i + width_]) *
					(l_values_[i - width_] - l_values_[i + width_]) +
					(a_values_[i - width_] - a_values_[i + width_]) *
					(a_values_[i - width_] - a_values_[i + width_]) +
					(b_values_[i - width_] - b_values_[i + width_]) *
					(b_values_[i - width_] - b_values_[i + width_]);
				gradients_[i] = (dx + dy);
			}
		}
	}

	// ============================================================================
	// Get the initial centers(seeds) based on given expected super pixel size.
	// ============================================================================
	void SuperPixel::GetInitialCenters(const int& expected_seg_size) {
		// Step 1: evenly dispatch the initial seeds(centers).
		int x_strips = cvFloor(static_cast<double>(width_) / expected_seg_size);
		int y_strips = cvFloor(static_cast<double>(height_) / expected_seg_size);
		int x_err = width_ - expected_seg_size * x_strips;
		int y_err = height_ - expected_seg_size * y_strips;
		float x_err_per_strip = static_cast<float>(x_err) / x_strips;
		float y_err_per_strip = static_cast<float>(y_err) / y_strips;
		float x_offset = expected_seg_size / 2.0;
		float y_offset = expected_seg_size / 2.0;
		for (int y = 0; y < y_strips; ++y) {
			float y_err = y * y_err_per_strip;
			for (int x = 0; x < x_strips; ++x) {
				float x_err = x * x_err_per_strip;
				int x_pos = std::min(cvRound(x * expected_seg_size + x_offset + x_err),
					(width_ - 1));
				int y_pos = std::min(cvRound(y * expected_seg_size + y_offset + y_err),
					(height_ - 1));
				k_centers_x_.push_back(x_pos);
				k_centers_y_.push_back(y_pos);
				int position = y_pos * width_ + x_pos;
				k_centers_l_.push_back(l_values_[position]);
				k_centers_a_.push_back(a_values_[position]);
				k_centers_b_.push_back(b_values_[position]);
			}
		}

		// Step 2: Find local lowest gradient positions in 3x3 area and perturb seeds.
		const int kDx8[8] = {-1, -1,  0,  1, 1, 1, 0, -1};
		const int kDy8[8] = { 0, -1, -1, -1, 0, 1, 1,  1};
		const int kSeedsNum = k_centers_l_.size();
		for (int n = 0; n < kSeedsNum; ++n) {
			int original_x = k_centers_x_[n];
			int original_y = k_centers_y_[n];
			int original_pos = original_y * width_ + original_x;
			int new_pos = original_pos;
			for (int i = 0; i < 8; ++i) {
				int temp_x = original_x + kDx8[i];
				int temp_y = original_y + kDy8[i];
				if (temp_x >= 0 && temp_x < width_ && temp_y >= 0 && temp_y < height_) {
					int temp_pos = temp_y * width_ + temp_x;
					if (gradients_[temp_pos] < gradients_[new_pos]) {
						new_pos = temp_pos;
					}
				}
			}
			if (original_pos != new_pos) {
				k_centers_x_[n] = new_pos % width_;
				k_centers_y_[n] = new_pos / width_;
				k_centers_l_[n] = l_values_[new_pos];
				k_centers_a_[n] = a_values_[new_pos];
				k_centers_b_[n] = b_values_[new_pos];
			}
		}
	}

	// ============================================================================
	// Iteratively do super pixel clustering.
	// Need post-processing to enforce connectivity.
	// ============================================================================
	void SuperPixel::ClusteringIteration(const int& expected_seg_size,
		const float& weight_m,
		int* temp_segmentation_map,
		int iterations) {
			int const kTotalPixelNum = width_ * height_;
			const int kSeedsNum = k_centers_l_.size();
			const int kWindowOffset = expected_seg_size * 2;
			//
			// A set of variables containing the segmentation result information
			// of each iteration.
			//
			// The number of pixels dispatched to each center(seed).
			std::vector<int> cluster_size(kSeedsNum, 0);
			// To calculate the average value of color, we need to store the sum
			// of pixel colors.
			std::vector<float> sum_l(kSeedsNum, 0.0);
			std::vector<float> sum_a(kSeedsNum, 0.0);
			std::vector<float> sum_b(kSeedsNum, 0.0);

			// To calculate the geometric center of each cluster, we need to store
			// the sum of x/y offsets.
			std::vector<int> sum_x(kSeedsNum, 0);
			std::vector<int> sum_y(kSeedsNum, 0);
			std::vector<int> sum_z(kSeedsNum, 0);

			// Store the distance from each pixel to its nearest clustering center.
			std::vector<float> min_distances(kTotalPixelNum, DBL_MAX);
			// The weighting variable between color hint and space(position) hint.
			float invert_weight = 1.0 /
				((expected_seg_size / weight_m) * (expected_seg_size / weight_m));

			// According to the original paper,
			// We need to set windows centered at the clustering centers,
			// and to look up all the pixels in the wondow for clustering.
			// Following variables define the window size and position.
			int x_start, y_start, x_end, y_end;
			// Temp variables for clustering.
			float l, a, b;
			float distance_color;
			float distance_space;
			float distance;
			for (int iter = 0; iter < iterations; ++iter) {
				// According to the paper,the convergence error drops sharply in a
				// few iterations. They propose to run 10 iterations for experiemnts.
				//
				// The centers moved since the last iteration, so the distances
				// have to start over. Without this a pixel could only ever move
				// to a center closer than its very first one.
				min_distances.assign(kTotalPixelNum, FLT_MAX);
				for (int n = 0; n < kSeedsNum; ++n) {
					// Do clustering for each of the clusters (seeds).
					y_start = std::max(0, k_centers_y_[n] - kWindowOffset);
					y_end = std::min(height_, k_centers_y_[n] + kWindowOffset);
					x_start = std::max(0, k_centers_x_[n] - kWindowOffset);
					x_end = std::min(width_, k_centers_x_[n] + kWindowOffset);
					for (int row = y_start; row < y_end; ++row) {
						for (int col = x_start; col < x_end; ++col) {
							int pos = row * width_ + col;
							l = l_values_[pos];
							a = a_values_[pos];
							b = b_values_[pos];
							
							distance_color = (l - k_centers_l_[n]) * (l - k_centers_l_[n]) +
								(a - k_centers_a_[n]) * (a - k_centers_a_[n]) +
								(b - k_centers_b_[n]) * (b - k_centers_b_[n]);
							
							distance_space = (col - k_centers_x_[n]) * (col - k_centers_x_[n]) +
								(row - k_centers_y_[n]) * (row - k_centers_y_[n]) +
								 0 ; // Here the z distance needs to be incorporated
							
							distance = distance_color + distance_space * invert_weight;
							if (distance < min_distances[pos]) {
								min_distances[pos] = distance;
								temp_segmentation_map[pos] = n;
							}
						}
					}
				}
				// After assigning pixels, recalculate the cluster centers for next iter.
				sum_l.assign(kSeedsNum, 0.0);
				sum_a.assign(kSeedsNum, 0.0);
				sum_b.assign(kSeedsNum, 0.0);
				sum_x.assign(kSeedsNum, 0);
				sum_y.assign(kSeedsNum, 0);
				cluster_size.assign(kSeedsNum, 0);
				for (int row = 0; row < height_; ++row) {
					for (int col = 0; col < width_; ++col) {
						int pos = row * width_ + col;
						// A pixel outside the window of every center has no label
						int label = temp_segmentation_map[pos];
						if (label < 0)
							continue;
						sum_l[label] += l_values_[pos];
						sum_a[label] += a_values_[pos];
						sum_b[label] += b_values_[pos];
						sum_y[label] += row;
						sum_x[label] += col;
						cluster_size[label] += 1;
					}
				}
				for (int k = 0; k < kSeedsNum; ++k) {
					if (cluster_size[k] <= 0) cluster_size[k] = 1;
					k_centers_l_[k] = sum_l[k] / cluster_size[k];
					k_centers_a_[k] = sum_a[k] / cluster_size[k];
					k_centers_b_[k] = sum_b[k] / cluster_size[k];
					k_centers_x_[k] = std::min(width_ - 1, cvRound(sum_x[k] / cluster_size[k]));
					k_centers_y_[k] = std::min(height_ - 1, cvRound(sum_y[k] / cluster_size[k]));
				}
			}

			sum_l.clear();
			sum_a.clear();
			sum_b.clear();
			sum_x.clear();
			sum_y.clear();
			sum_z.clear();
	}

	// ============================================================================
	// Post-processing. Enforce connectivity.
	// After clustering iterations, a few stray labels may remian.
	// That is, a few pixels in the vicinity of a large segment having the same
	// label but not connected to it. We enforce connectivity finally by relabeling
	// disjoint segments with the labels of the largest neighboring cluster.
	// ============================================================================
	void SuperPixel::EnforceConnectivity(const int* temp_segmentation_map,
		const int& expected_seg_size) {
			const int kDx4[4] = {-1, 0, 1, 0};
			const int kDy4[4] = {0, -1, 0, 1};
			const int kAverageSize = expected_seg_size * expected_seg_size;
			const int kTotalPixelNum = width_ * height_;
			int segment_index = 0;
			int i = 0;
			int adjacent_index = 0;
			int* x_pos = new int[kTotalPixelNum];
			int* y_pos = new int[kTotalPixelNum];

			for (int row = 0; row < height_; ++row) {
				for (int col = 0; col < width_; ++col) {
					// We initialize all the elements in segmentation_map as -1.
					// Then by Traversing all the pixels, we assign them with segment
					// indexes. Since segmentation_map_ only contains
					// the final segmentation result, if it is less than 0, we
					// need to process the current pixel and get its segmentation result.
					if (segmentation_map_[i] < 0) {
						segmentation_map_[i] = segment_index;
						// Step 1:
						// Quickly find an adjacent label for use later if needed.
						for (int n = 0; n < 4; n++) {
							int x = col + kDx4[n];
							int y = row + kDy4[n];
							if ((x >= 0 && x < width_) && (y >= 0 && y < height_)) {
								int pos = y * width_ + x;
								if (segmentation_map_[pos] >= 0)
									adjacent_index = segmentation_map_[pos];
							}
						}
						// Step 2: traverse from the current pixel and find all the
						// connected components. Store their x and y positions in
						// "x_pos" and "y_pos". "*count" is the number of pixels in
						// current segment.
						x_pos[0] = col;
						y_pos[0] = row;
						// Store number of pixels in current segment.
						// x_pos/y_pos double as the queue. This used to be a
						// recursive call per pixel, which can run out of stack on
						// a large connected area.
						int num_of_pixels = 1;
						const int old_index = temp_segmentation_map[i];
						for (int c = 0; c < num_of_pixels; ++c) {
							for (int n = 0; n < 4; n++) {
								int x = x_pos[c] + kDx4[n];
								int y = y_pos[c] + kDy4[n];
								if ((x >= 0 && x < width_) && (y >= 0 && y < height_)) {
									int pos = y * width_ + x;
									if (segmentation_map_[pos] < 0 &&
										temp_segmentation_map[pos] == old_index) {
											x_pos[num_of_pixels] = x;
											y_pos[num_of_pixels] = y;
											segmentation_map_[pos] = segment_index;
											num_of_pixels++;
									}
								}
							}
						}
						// Step 3: check if current segment is too small.
						// The limit is defined as half of the expected super pixel size.
						// If the current segment is too small, replace it with adjacent
						// pixel's segment index.
						if (num_of_pixels <= (kAverageSize >> 2)) {
							for (int c = 0; c < num_of_pixels; ++c) {
								int ind = y_pos[c] * width_ + x_pos[c];
								// Replace the segmentation label with adjacent pixel's label.
								segmentation_map_[ind] = adjacent_index;
							}
							segment_index--;
						}
						segment_index++;
					}
					i++;
				}
			}
			num_segments_ = segment_index;
			if (x_pos) {
				delete [] x_pos;
				x_pos = NULL;
			}
			if (y_pos) {
				delete [] y_pos;
				y_pos = NULL;
			}
	}

}  // namespace ncmec
