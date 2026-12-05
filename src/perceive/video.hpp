#ifndef VIDEO_H
#define VIDEO_H

#include <string>

// Headers for V4L2
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>

#include <opencv2/core.hpp>

#include "framebus_channel.hpp"  // CFrameBusChannelClient - group B (CA-0066)

namespace de
{
namespace tracker
{

class CVideo
{

    public:
    
        /**
         * @brief Wrapper for the ioctl system call that handles interrupted system calls.
         *
         * This function repeatedly calls ioctl until it either succeeds or fails for a reason
         * other than being interrupted by a signal (EINTR). This is useful for ensuring that
         * transient interruptions do not cause the operation to fail.
         *
         * @param fh      File handle on which to perform the ioctl operation.
         * @param request Device-dependent request code.
         * @param arg     Pointer to memory containing arguments for the ioctl request.
         * @return        Result of the ioctl call. Returns -1 on error, otherwise returns the result of ioctl.
         */
        static inline int xioctl(int fh, unsigned long request, void *arg) {
            int r;
            do {
                r = ioctl(fh, request, arg);
            } while (-1 == r && EINTR == errno);
            return r;
        }

        static bool getVideoResolution(const std::string& video_device_path, unsigned int& width, unsigned int& height);
        static bool getMaxSupportedResolution(const std::string& video_device_path, unsigned int& max_width, unsigned int& max_height);

        static int findVideoDeviceIndex(const std::string& targetDeviceName);

    private:

        static std::string trim(const std::string& str);
};

/**
 * @brief de_capture channel-socket source for Linux (CA-0066): the
 *        group-B consumer side of the frame bus. source=framebus names
 *        a de_capture channel socket (frame_bus_socket / resolved from
 *        frame_bus_channel); the manager routes the channel to a
 *        camera and may close the socket on a route change or a worker
 *        swap - read() reconnects and reports the served cam_id.
 */
class CFrameBusChannelCapture
{
    public:

        /**
         * @brief Remember the channel socket and request profile, then
         *        try the first connect. A failed connect is not fatal -
         *        de_capture and its routes come up in any order, so
         *        read() keeps retrying like a re-created v4l2loopback
         *        device.
         */
        bool open (const std::string& socket_path,
                   int desired_width, int desired_height);

        void close ();

        /**
         * @brief true while the channel socket is connected - the
         *        mapped ring is readable. A manager close (route
         *        change, worker swap) leaves it closed until read()
         *        reconnects.
         */
        bool isOpen () const;

        /**
         * @brief The configured expected frame size so a mismatch with
         *        the served frame size is logged once. 0/0 disables the
         *        check.
         */
        inline void setExpectedSize (const int width, const int height)
        {
            m_expected_width = width;
            m_expected_height = height;
        }

        /**
         * @brief Copy the newest ring slot into frame as BGR and stamp
         *        tm_capture (monotonic us), waiting up to the internal
         *        timeout for a fresh seq. Reconnects when the manager
         *        closed the socket.
         * @return false on timeout - the caller counts consecutive
         *         failures like empty V4L2 reads.
         */
        bool read (cv::Mat& frame, uint64_t& tm_capture);

        /**
         * @brief true once after the channel started serving a
         *        different cam_id than before - a route change.
         */
        bool consumeRouteChanged () { return m_client.consumeRouteChanged(); }

        /// cam_id the channel serves now ("" while not connected)
        std::string servedCamId () const { return m_client.servedCamId(); }

    private:

        /**
         * @brief One connect attempt honoring the profile fallback: the
         *        desired profile while m_native_request is off, the
         *        native ring once a refusal showed the profile cannot
         *        be served.
         */
        bool tryConnect ();
        static cv::Mat channelViewToBgr (const FrameBusChannelView& view);

    private:
        CFrameBusChannelClient m_client;
        std::string m_socket_path;
        int m_desired_width = 0;
        int m_desired_height = 0;
        bool m_native_request = false;
        uint64_t m_last_seq = 0;
        uint64_t m_frames_received = 0;
        int m_expected_width = 0;
        int m_expected_height = 0;
        bool m_size_logged = false;
};

}
}

#endif
