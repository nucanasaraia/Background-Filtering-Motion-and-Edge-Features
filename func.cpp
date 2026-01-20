/**
 * @file fsiv_funcs.cpp
 * @brief Implementation of background filtering utilities using motion detection and edge analysis.
 */

#include "fsiv_funcs.hpp"
#include <algorithm>

void fsiv_to_grayscale(const Mat& bgr, Mat& gray)
{
    cvtColor(bgr, gray, COLOR_BGR2GRAY);
}

void fsiv_compute_optical_flow_farneback(
    const Mat& prev_gray,
    const Mat& gray,
    Mat& flow,
    double pyr_scale, int levels, int winsize,
    int iterations, int poly_n, double poly_sigma)
{
    calcOpticalFlowFarneBack(
        prev_gray, gray, flow, pyr_scale, levels,
        winsize, iterations, poly_n, poly_sigma, 
        OPTFLOW_FARNEBACK_GAUSSIAN
    );
}

void fsiv_flow_magnitude(const Mat& flow, Mat& mag)
{
    vector<Mat> flow_components(2);
    split(flow, flow_components);

    magnitude(flow_components[0], flow_components[1], mag);
}

void fsiv_motion_mask_from_mag(const Mat& mag, float t_flow, Mat& mask)
{
    threshold(mag, mask, t_flow, 255.0, THRESH_BINARY);
    mask.convertTo(mask, CV_8U);
}

void fsiv_update_running_mask(
    Mat& prev_mask_f, const Mat& curr_mask_u, float alpha, Mat& out_mask_u)
{
    if(prev_mask_f.empty())
        curr_mask_u.convertTo(prev_mask_f, CV_32F, 1.0 / 255.0);
    
    Mat curr_mask_f;
    curr_mask_u.convertTo(curr_mask_f, CV_32F, 1.0 / 255.0);

    addWeighted(prev_mask_f, alpha, curr_mask_f, 1.0f - alpha, 0.0, prev_mask_f);
    prev_mask_f.convertTo(out_mask_u, CV_8U, 255.0);

    threshold(out_mask_u, out_mask_u, 128.0, 255.0, THRESH_BINARY);
}

void fsiv_compute_edges(const Mat& gray, int low, int high, Mat& edges)
{
    Canny(gray, edges, low, high);
}

void fsiv_refine_foreground_mask(
    const Mat& motion_u,
    const Mat& edges_u,
    int dilate_radius,
    Mat& refined_u)
{
    Mat edges_dilated, motion_dilated, edge_motion;
    Mat kernel = getStructuringElement(
        MORPH_ELLIPSE,
        Size(2 * dilate_radius + 1, 2 * dilate_radius + 1)
    );
    dilate(edges_u, edges_dilated, kerel);

    dilate(motion_u, motion_dilated, kernel);

    bitwise_and(edges_dilated, motion_dilated, edge_motion);

    bitwise_or(motion_u, edge_motion, refined_u);

    morphologyEx(refined_u, refined_u, MORPH_CLOSE, kernel);
    morphologyEx(refined_u, refined_u, MORPH_OPEN, kernel);

}

void fsiv_apply_background_blur(
    const Mat& bgr, const Mat& fg_mask_u, int blur_radius, Mat& out_bgr)
{
    if(blur_radius == 0)
    {
        bgr.copyTo(out_bgr);
        return;
    }
    
    Mat blurred_frame;
    int kernel = 2 * blur_radius + 1;
    GaussianBlur(bgr, blurred_frame, Size(kernel, kernel), 0);

    blurred_frame.copyTo(out_bgr);
    bgr.copyTo(out_bgr, fg_mask_u);
}