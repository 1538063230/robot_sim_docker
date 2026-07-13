#include "recognize.h"
#include "logger.h"

#define math_pi 3.1415926

cv::Mat RGB_img, IR_img, Depth_img;
bool RGB_update_flag = 0, IR_update_flag = 0, Depth_update_flag = 0;

void rgb_Callback(const sensor_msgs::ImageConstPtr &msg)
{
	RGB_update_flag = 0;
	try
	{
		RGB_img = cv_bridge::toCvShare(msg, "bgr8")->image.clone();
		RGB_update_flag = 1;
		static int count = 0;
		count++;
		if (count % 30 == 0)
		{
			LOGI("Camera", "RGB callback: size=" + std::to_string(RGB_img.cols) + "x" + std::to_string(RGB_img.rows));
		}
	}
	catch (cv_bridge::Exception &e)
	{
		LOGE("Camera", "RGB convert error: " + std::string(e.what()));
	}
}

void depth_Callback(const sensor_msgs::ImageConstPtr &msg)
{
	Depth_update_flag = 0;
	try
	{
		cv::Mat Depth_img_32FC1 = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::TYPE_32FC1)->image.clone();
		Depth_img_32FC1.convertTo(Depth_img, CV_16U, 65535.0 / 1.0, 0.0);
		Depth_update_flag = 1;
		static int count = 0;
		count++;
		if (count % 30 == 0)
		{
			LOGI("Camera", "Depth callback: size=" + std::to_string(Depth_img.cols) + "x" + std::to_string(Depth_img.rows));
		}
	}
	catch (cv_bridge::Exception &e)
	{
		LOGE("Camera", "Depth convert error: " + std::string(e.what()));
	}
}

void bar_callback(int, void *mat)
{
}

double mat_ir2rgb[] = {1.000024, -0.000215, 0.008221, -17.652585, 0.000066, 0.999908, 0.345271, -0.007065};

void Depth2RGB(cv::Mat &Depth_img, cv::Mat &dst, const double *W)
{
	double z;
	uint16_t u_ir, v_ir, d;
	uint16_t u_rgb, v_rgb;
	uint16_t u_rgb_old = 0;
	cv::Mat newdepth(Depth_img.rows, Depth_img.cols, CV_16UC1, cv::Scalar(0));
	static int count = 1;
	for (v_ir = 0; v_ir < Depth_img.rows; v_ir++)
	{
		for (u_ir = 0; u_ir < Depth_img.cols; u_ir++)
		{
			int type = Depth_img.type();
			d = Depth_img.at<uint16_t>(v_ir, u_ir);
			z = (double)d / 65535.0;
			u_rgb = (uint16_t)((W[0] * (double)u_ir + W[1] * (double)v_ir + W[2] + W[3] / z));
			v_rgb = (uint16_t)((W[4] * (double)u_ir + W[5] * (double)v_ir + W[6] + W[7] / z));

			if (u_rgb >= 0 && u_rgb <= newdepth.cols && v_rgb >= 0 && v_rgb <= newdepth.rows)
			{
				int delta = u_rgb - u_rgb_old - 1;
				if (delta > 0)
				{
					for (int i = 0; i < delta + 1; i++)
					{
						uint16_t *val = (uint16_t *)newdepth.ptr<uchar>(v_rgb) + u_rgb_old + i + 1;
						*val = d;
					}
					u_rgb_old = u_rgb;
				}
				else
				{
					uint16_t *val = (uint16_t *)newdepth.ptr<uchar>(v_rgb) + u_rgb;
					*val = d;
					u_rgb_old = u_rgb;
				}
			}
		}
	}
	dst = newdepth;
}

double get_depth(uint16_t u_rgb, uint16_t v_rgb, cv::Mat &Depth_img)
{
	return Depth_img.at<uint16_t>(u_rgb, v_rgb) / 65535.0;
}

double qw = 0;
double qx = 1;
double qy = 0;
double qz = 0;
double tx = 0.0175;
double ty = 0.128;
double tz = 0.1425;

cv::Mat hand_eye_quaternion = (cv::Mat_<float>(4, 1) << qw, qx, qy, qz);

cv::Mat Quaternion2Matrix(cv::Mat q)
{
	float w = q.at<float>(0);
	float x = q.at<float>(1);
	float y = q.at<float>(2);
	float z = q.at<float>(3);

	float xx = x * x;
	float yy = y * y;
	float zz = z * z;
	float xy = x * y;
	float wz = w * z;
	float wy = w * y;
	float xz = x * z;
	float yz = y * z;
	float wx = w * x;

	float ret[4][4];
	ret[0][0] = 1.0f - 2 * (yy + zz);
	ret[0][1] = 2 * (xy - wz);
	ret[0][2] = 2 * (wy + xz);
	ret[0][3] = 0.0f;

	ret[1][0] = 2 * (xy + wz);
	ret[1][1] = 1.0f - 2 * (xx + zz);
	ret[1][2] = 2 * (yz - wx);
	ret[1][3] = 0.0f;

	ret[2][0] = 2 * (xz - wy);
	ret[2][1] = 2 * (yz + wx);
	ret[2][2] = 1.0f - 2 * (xx + yy);
	ret[2][3] = 0.0f;

	ret[3][0] = 0.0f;
	ret[3][1] = 0.0f;
	ret[3][2] = 0.0f;
	ret[3][3] = 1.0f;

	return cv::Mat(4, 4, CV_32FC1, ret).clone();
}

cv::Mat get_camra_frame_pos(cv::Point picture_frame_pos, double z)
{
	double fx, fy, cx, cy, k1, k2, k3, p1, p2;
	fx = 1178.7329083650782;
	fy = 1178.7329083650782;
	cx = 640;
	cy = 360;
	k1 = 0;
	k2 = 0;
	k3 = 0;
	p1 = 0;
	p2 = 0;

	cv::Mat cameraMatrix = (cv::Mat_<float>(3, 3) << fx, 0.0, cx,
							0.0, fy, cy,
							0.0, 0.0, 1.0);
	cv::Mat distCoeffs = (cv::Mat_<float>(5, 1) << k1, k2, p1, p2, k3);

	cv::Mat input_pos = (cv::Mat_<float>(3, 1) << picture_frame_pos.x, picture_frame_pos.y, 1.0);

	cv::Mat camra_frame_pos_3x1 = cameraMatrix.inv() * z * input_pos;

	cv::Mat camra_frame_pos_4x1 = (cv::Mat_<float>(4, 1) << camra_frame_pos_3x1.at<float>(0, 0),
								   camra_frame_pos_3x1.at<float>(0, 1),
								   camra_frame_pos_3x1.at<float>(0, 2),
								   1.0);
	return camra_frame_pos_4x1;
}

void center_g(const vector<cv::Point> contour, cv::Point &center)
{
	cv::Moments mu;
	mu = moments(contour, false);
	center.x = mu.m10 / mu.m00;
	center.y = mu.m01 / mu.m00;
}

float distance(cv::Point p1, cv::Point p2)
{
	float distance = sqrt(pow((p1.x - p2.x), 2) + pow((p1.y - p2.y), 2));
	return distance;
}

void get_grasp_point(vector<cv::Point> &pts, cv::Point &center, double *main_direction, double *grasp_distance, cv::Mat &to_draw)
{
	cv::Mat data_pts = cv::Mat(pts.size(), 2, CV_64FC1);
	for (int i = 0; i < data_pts.rows; ++i)
	{
		data_pts.at<double>(i, 0) = pts[i].x;
		data_pts.at<double>(i, 1) = pts[i].y;
	}
	cv::PCA pca_analysis(data_pts, cv::Mat(), CV_PCA_DATA_AS_ROW);
	center_g(pts, center);
	vector<cv::Point2d> eigen_vecs(2);
	vector<double> eigen_val(2);
	for (int i = 0; i < 2; ++i)
	{
		eigen_vecs[i] = cv::Point2d(pca_analysis.eigenvectors.at<double>(i, 0), pca_analysis.eigenvectors.at<double>(i, 1));
		eigen_val[i] = pca_analysis.eigenvalues.at<double>(i, 0);
	}
	circle(to_draw, center, 3, CV_RGB(0, 255, 0), -1);
	line(to_draw, center, center + 0.02 * cv::Point(eigen_vecs[0].x * 3000, eigen_vecs[0].y * 3000), CV_RGB(255, 0, 0));
	line(to_draw, center, center + 0.02 * cv::Point(eigen_vecs[1].x * 3000, eigen_vecs[1].y * 3000), CV_RGB(0, 0, 255));

	*main_direction = atan2(eigen_vecs[0].y, eigen_vecs[0].x) * 180 / math_pi;
	cv::RotatedRect rRect = cv::RotatedRect(center, cv::Size(50, 150), *main_direction);
	cv::Point2f vertices[4];
	rRect.points(vertices);
	for (int i = 0; i < 4; i++)
		line(to_draw, vertices[i], vertices[(i + 1) % 4], cv::Scalar(0, 255, 0), 3);

	*main_direction = -90 - *main_direction;

	cv::Rect boundRect = boundingRect(cv::Mat(pts));

	float delat = eigen_vecs[1].y / eigen_vecs[1].x;
	cv::Point2f line_end_1 = cv::Point2f((boundRect.y - center.y) / delat + center.x, boundRect.y);
	cv::Point2f line_end_2 = cv::Point2f((boundRect.y + boundRect.height - center.y) / delat + center.x, boundRect.y + boundRect.height);
	cv::LineIterator it_sub(to_draw, line_end_1, line_end_2, 8);
	vector<cv::Point> grasp_point;
	vector<int> best_point_index;
	for (int i = 0; i < it_sub.count; i++, ++it_sub)
	{
		cv::Point pt(it_sub.pos());
		if (abs(pointPolygonTest(pts, pt, true)) < 1)
		{
			grasp_point.push_back(pt);
		}
	}
	*grasp_distance = distance(grasp_point[0], grasp_point[grasp_point.size() - 1]);
}

cv::Point target_pos;
cv::Point3f target_pos_3d;
double main_direction;
double grasp_distance;
int CannySize = 30, DilateSize = 4, GaussianSize = 3;

void recognize_init()
{
	cv::namedWindow("bar_window");
	cv::moveWindow("bar_window", 0, 0);

	cv::createTrackbar("GaussianSize", "bar_window", &GaussianSize, 255, bar_callback);
	cv::createTrackbar("CannySize", "bar_window", &CannySize, 255, bar_callback);
	cv::createTrackbar("penzhang", "bar_window", &DilateSize, 255, bar_callback);
}

cv::Point3f recognize(cv::Mat RGB_mask)
{
	cv::Mat registration_depth(Depth_img.rows, Depth_img.cols, CV_16UC1, cv::Scalar(0));
	Depth2RGB(Depth_img, registration_depth, mat_ir2rgb);
	cv::imshow("registration_depth", registration_depth);

	cv::Mat RGB_diff, RGB_diff_gray, RGB_diff_bin, RGB_diff_canny;
	RGB_diff = abs(RGB_img - RGB_mask);
	cv::imshow("3 RGB_diff", RGB_diff);
	GaussianBlur(RGB_diff, RGB_diff, cv::Size(GaussianSize * 2 + 1, GaussianSize * 2 + 1), 3, 3);
	cvtColor(RGB_diff, RGB_diff_gray, CV_BGR2GRAY);
	threshold(RGB_diff_gray, RGB_diff_bin, 5, 255, cv::THRESH_BINARY);
	cv::imshow("4 RGB_diff_bin", RGB_diff_bin);

	cv::Mat seg_result;
	bitwise_and(RGB_img, RGB_img, seg_result, RGB_diff_bin);
	cv::imshow("seg_result", seg_result);

	cv::Mat img_show1 = RGB_img.clone();
	cv::Mat img_show2 = RGB_img.clone();
	cv::Mat img_show3 = RGB_img.clone();

	Canny(RGB_diff_gray, RGB_diff_canny, CannySize, 3 * CannySize, 3);
	cv::imshow("4 canny", RGB_diff_canny);

	cv::Mat element = getStructuringElement(cv::MORPH_RECT, cv::Size(DilateSize, DilateSize));
	dilate(RGB_diff_canny, RGB_diff_canny, element);
	cv::imshow("5 dilate_result", RGB_diff_canny);

	erode(RGB_diff_canny, RGB_diff_canny, element);
	imshow("6 erode_result", RGB_diff_canny);

	vector<vector<cv::Point>> contours;
	findContours(RGB_diff_bin, contours, CV_RETR_TREE, CV_CHAIN_APPROX_NONE);

	size_t biggest_contours_size = 0;
	vector<cv::Point> biggest_contours;
	int biggest_index = 0;
	for (size_t i = 0; i < contours.size(); i++)
	{
		if (biggest_contours_size < contours[i].size())
		{
			biggest_contours_size = contours[i].size();
			biggest_contours = contours[i];
			biggest_index = i;
		}
	}

	if (biggest_contours.size() > 0)
	{
		get_grasp_point(biggest_contours, target_pos, &main_direction, &grasp_distance, img_show1);
		drawContours(img_show1, contours, biggest_index, cv::Scalar(255, 0, 255), 2);
		imshow("7 The biggest contour and final result", img_show1);

		double target_pos_height = get_depth(target_pos.y, target_pos.x, registration_depth);

		cv::Mat camra_frame_pos_4x1 = get_camra_frame_pos(target_pos, target_pos_height);

		cv::Mat R = Quaternion2Matrix(hand_eye_quaternion);

		cv::Mat T = (cv::Mat_<float>(4, 4) << 1.0, 0.0, 0.0, -tx,
					 0.0, 1.0, 0.0, -ty,
					 0.0, 0.0, 1.0, -tz,
					 0.0, 0.0, 0.0, 1.0);

		cv::Mat gripper_frame_pos_4x1 = R * T * camra_frame_pos_4x1;

		cv::Mat world_frame_pos_3x1 = (cv::Mat_<float>(3, 1) << gripper_frame_pos_4x1.at<float>(0, 0) - 0.16385,
									   gripper_frame_pos_4x1.at<float>(0, 1) + 0.67312,
									   gripper_frame_pos_4x1.at<float>(0, 2) + 0.3355);

		cv::Point3f result(world_frame_pos_3x1.at<float>(0, 0), world_frame_pos_3x1.at<float>(0, 1), world_frame_pos_3x1.at<float>(0, 2));
		target_pos_3d = result;
		return result;
	}
	else
	{
		return cv::Point3f(-0.11, 0.67, 0.1);
	}
}
