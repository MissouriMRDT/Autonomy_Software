/******************************************************************************
 * @brief Defines the PIXEL_FORMATS enumerator used throughout the vision code.
 *
 * @file FetchContainers.hpp
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2023-09-16
 *
 * @copyright Copyright Mars Rover Design Team 2023 - All Rights Reserved
 ******************************************************************************/

#ifndef FETCH_CONTAINERS_HPP
#define FETCH_CONTAINERS_HPP

/// \cond
// Several vision headers rely on this one for the OpenCV and Stereolabs types.
#include <future>
#include <opencv2/opencv.hpp>
#include <sl/Camera.hpp>

/// \endcond

// Declare global/file-scope enumerator.
enum class PIXEL_FORMATS
{
    eRGB,
    eBGR,
    eRGBA,
    eBGRA,
    eARGB,
    eABGR,
    eRGBE,
    eXYZ,
    eXYZBGRA,
    eXYZRGBA,
    eZED,
    eGrayscale,
    eDepthImage,
    eDepthMeasure,
    eCMYK,
    eYUV,
    eYUYV,
    eYUVJ,
    eHSV,
    eHSL,
    eSRGB,
    eLAB,
    eArucoDetection,
    eObjectDetection,
    eObstacleDetection,
    eDepthDetection,
    eTorchDetection,
    eUNKNOWN
};

#endif
