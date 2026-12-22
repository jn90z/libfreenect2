#pragma once
// Optional OpenCV 4.6 adapter. Keep the CPU-only scanner free of OpenCV.
// API: https://docs.opencv.org/4.6.0/d9/d6a/group__aruco.html
#include "marker_observation.h"
#include <opencv2/aruco.hpp>

namespace component_finder::scan {
inline std::vector<MarkerObservation> detectFixtureMarkers(const FixtureProfile &fixture,const CameraProfile &camera,
  const std::vector<uint8_t> &gray,const std::vector<float> &depth){
  if(!valid(fixture)||fixture.markers.size()<3||!valid(camera)||
     gray.size()!=uint64_t(camera.width)*camera.height||depth.size()!=gray.size())
    throw std::invalid_argument("Invalid registered detector frame");
  // The first detector supports precisely this documented dictionary. Marker
  // IDs in the fixture must correspond to printed DICT_4X4_1000 markers.
  const auto dictionary=cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_1000);
  auto parameters=cv::aruco::DetectorParameters::create();
  parameters->cornerRefinementMethod=cv::aruco::CORNER_REFINE_SUBPIX;
  const cv::Mat image(int(camera.height),int(camera.width),CV_8UC1,const_cast<uint8_t*>(gray.data()));
  std::vector<int> ids;std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(image,dictionary,corners,ids,parameters);
  if(ids.size()!=corners.size())throw std::runtime_error("Unexpected detector result");
  std::vector<MarkerObservation> result;
  for(size_t i=0;i<ids.size();++i){
    if(ids[i]<0||corners[i].size()!=4)continue;
    const auto id=unsigned(ids[i]);
    if(std::none_of(fixture.markers.begin(),fixture.markers.end(),[&](const auto &m){return m.id==id;}))continue;
    MarkerPixels marker{id,{}};
    for(size_t j=0;j<4;++j)marker.corners[j]={corners[i][j].x,corners[i][j].y};
    if(auto observed=observeMarker(camera,depth,marker)){
      if(result.size()>=64)throw std::runtime_error("Too many detected fixture markers");
      result.push_back(*observed);
    }
  }
  // Stable output order for replay and diagnostics; duplicate IDs remain
  // explicit so the downstream pose fit can reject ambiguous correspondence.
  std::sort(result.begin(),result.end(),[](const auto &a,const auto &b){return a.id<b.id;});
  return result;
}
} // namespace component_finder::scan
