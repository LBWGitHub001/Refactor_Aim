#include <fmt/format.h>

#include <fstream>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>

#include "calibration/exiter.hpp"

// 定义命令行参数
const std::string keys =
  "{help h usage ? |                               | 输出命令行参数说明 }"
  "{start-index s  | 0                             | 视频起始帧下标 }"
  "{end-index e    | -1                            | 视频结束帧下标 }"
  "{output-path p  | records/Big/2024-05-14_11-6-26 | avi和txt文件的路径 }"
  "{@input-path    |                               | avi和txt文件的路径 }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_path = cli.get<std::string>(0);
  auto output_path = cli.get<std::string>("output-path");
  auto start_index = cli.get<int>("start-index");
  auto end_index = cli.get<int>("end-index");
  std::cout << start_index << std::endl;

  tools::Exiter exiter;

  auto video_path = fmt::format("{}.avi", input_path);
  auto text_path = fmt::format("{}.txt", input_path);
  cv::VideoCapture video(video_path);
  std::ifstream text(text_path);

  video.set(cv::CAP_PROP_POS_FRAMES, start_index);
  for (int i = 0; i < start_index; i++) {
    double t, w, x, y, z;
    text >> t >> w >> x >> y >> z;
  }

  int frameWidth = static_cast<int>(video.get(cv::CAP_PROP_FRAME_WIDTH));
  int frameHeight = static_cast<int>(video.get(cv::CAP_PROP_FRAME_HEIGHT));
  double fps = video.get(cv::CAP_PROP_FPS);
  int fourcc = static_cast<int>(video.get(cv::CAP_PROP_FOURCC));

  auto outvideo_path = fmt::format("{}.avi", output_path);
  auto outtext_path = fmt::format("{}.txt", output_path);
  cv::VideoWriter outvideo(outvideo_path, fourcc, fps, cv::Size(frameWidth, frameHeight));
  std::ofstream outtext(outtext_path);

  std::string line;
  cv::Mat img;

  for (int frame_count = start_index; !exiter.exit(); frame_count++) {
    if (end_index > 0 && frame_count > end_index) break;

    video.read(img);
    if (img.empty()) break;

    outvideo.write(img);

    std::getline(text, line);
    outtext << line << std::endl;

    cv::resize(img, img, cv::Size(static_cast<int>(img.cols * 0.8), static_cast<int>(img.rows * 0.8)));
    cv::imshow("result", img);

    int key = cv::waitKey(1);
    if (key == 'q') break;
  }
  cv::destroyAllWindows();
  text.close();
  outtext.close();

  return 0;
}
