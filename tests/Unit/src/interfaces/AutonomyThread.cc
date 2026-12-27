/******************************************************************************
 * @brief Unit test for the AutonomyThread interface.
 *
 * @file AutonomyThread.cc
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2026-12-24
 *
 * @copyright Copyright Mars Rover Design Team 2026 - All Rights Reserved
 ******************************************************************************/

#include "../../../../src/interfaces/AutonomyThread.hpp"

/// \cond
#include <atomic>
#include <chrono>
#include <gtest/gtest.h>
#include <pthread.h>
#include <string>
#include <thread>

/// \endcond

/******************************************************************************
 * @brief Minimal AutonomyThread child that counts its iterations and pooled tasks.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2026-12-24
 ******************************************************************************/
class CountingThread : public AutonomyThread<void>
{
    public:
        /******************************************************************************
         * @brief Construct a new Counting Thread object.
         *
         * @param nMaxIPS - The iteration rate limit for the thread.
         *
         * @author clayjay3 (claytonraycowen@gmail.com)
         * @date 2026-12-24
         ******************************************************************************/
        explicit CountingThread(const int nMaxIPS)
        {
            // Limit the loop rate and name the thread.
            this->SetMainThreadIPSLimit(nMaxIPS);
            this->SetMainThreadName("CountingThreadLongName");
        }

        /******************************************************************************
         * @brief Destroy the Counting Thread object.
         *
         * @author clayjay3 (claytonraycowen@gmail.com)
         * @date 2026-12-24
         ******************************************************************************/
        ~CountingThread()
        {
            // Stop the thread before this class's members are destroyed.
            this->RequestStop();
            this->Join();
        }

        // Expose the pool utilities so the tests can drive them directly.
        using AutonomyThread::GetPoolNumOfThreads;
        using AutonomyThread::JoinPool;
        using AutonomyThread::PoolJoinable;
        using AutonomyThread::RunDetachedPool;

        // Counters and settings shared with the tests.
        std::atomic<int> m_nIterations{0};
        std::atomic<int> m_nPooledTasks{0};
        std::atomic<int> m_nWorkMilliseconds{0};
        std::atomic<int> m_nOverrunMilliseconds{0};    // Work added to the next iteration only.
        std::string m_szObservedName;                  // Written on the first iteration only; read it after Join().

    private:
        /******************************************************************************
         * @brief Count one iteration, optionally doing some simulated work.
         *
         * @author clayjay3 (claytonraycowen@gmail.com)
         * @date 2026-12-24
         ******************************************************************************/
        void ThreadedContinuousCode() override
        {
            // Store the OS thread name once.
            if (m_nIterations.fetch_add(1) == 0)
            {
                char aName[16] = {};
                pthread_getname_np(pthread_self(), aName, sizeof(aName));
                m_szObservedName = aName;
            }

            // Simulate work that takes up part of the period.
            std::this_thread::sleep_for(std::chrono::milliseconds(m_nWorkMilliseconds.load() + m_nOverrunMilliseconds.exchange(0)));
        }

        /******************************************************************************
         * @brief Count one pooled task.
         *
         * @author clayjay3 (claytonraycowen@gmail.com)
         * @date 2026-12-24
         ******************************************************************************/
        void PooledLinearCode() override { m_nPooledTasks.fetch_add(1); }
};

/******************************************************************************
 * @brief The loop must never run faster than its limit, and work done inside an
 *      iteration must come out of that iteration's period rather than adding to it.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2026-12-24
 ******************************************************************************/
TEST(AutonomyThreadTests, HoldsIterationRateLimit)
{
    // 50 iterations per second with 10ms of work inside each 20ms period.
    CountingThread thCounter(50);
    thCounter.m_nWorkMilliseconds = 10;
    thCounter.Start();

    // Count the iterations over a measured span.
    const int nStartCount                               = thCounter.m_nIterations.load();
    const std::chrono::steady_clock::time_point tmStart = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    const int nCount      = thCounter.m_nIterations.load() - nStartCount;
    const double dSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - tmStart).count();

    // The upper bound is exact apart from edge effects. The lower bound is loose so a busy CI machine still
    // passes, but it is above the 33 per second that adding the work to the period would give.
    EXPECT_LE(nCount, 50.0 * dSeconds + 2.0);
    EXPECT_GE(nCount, 38.0 * dSeconds);
}

/******************************************************************************
 * @brief After an iteration overruns its period the loop must carry on at its normal
 *      rate instead of running iterations back to back to catch up.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2026-12-24
 ******************************************************************************/
TEST(AutonomyThreadTests, DoesNotBurstAfterOverrun)
{
    // Run normally with a 10ms period.
    CountingThread thCounter(100);
    thCounter.Start();

    // Start counting before the overrun, so iterations made right after it are included.
    const int nStartCount                               = thCounter.m_nIterations.load();
    const std::chrono::steady_clock::time_point tmStart = std::chrono::steady_clock::now();

    // Make one iteration take 300ms, then let the loop run for a while after it.
    thCounter.m_nOverrunMilliseconds = 300;
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    const int nCount      = thCounter.m_nIterations.load() - nStartCount;
    const double dSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - tmStart).count();

    // The slow iteration was picked up.
    EXPECT_EQ(thCounter.m_nOverrunMilliseconds.load(), 0);
    // The time lost to it must stay lost. Catching up would bring the count back to 100 per second.
    EXPECT_LE(nCount, 100.0 * (dSeconds - 0.3) + 5.0);
}

/******************************************************************************
 * @brief The pool must not exist until it is used, and every pool accessor must be safe
 *      to call before then.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2026-12-24
 ******************************************************************************/
TEST(AutonomyThreadTests, PoolIsCreatedOnFirstUse)
{
    // Nothing has used the pool yet.
    CountingThread thCounter(100);
    EXPECT_EQ(thCounter.GetPoolNumOfThreads(), 0);
    EXPECT_TRUE(thCounter.PoolJoinable());
    thCounter.JoinPool();

    // The first use creates it at the requested size and runs every task.
    thCounter.RunDetachedPool(8, 3);
    thCounter.JoinPool();
    EXPECT_EQ(thCounter.GetPoolNumOfThreads(), 3);
    EXPECT_EQ(thCounter.m_nPooledTasks.load(), 8);

    // Asking for a different size resizes the same pool.
    thCounter.RunDetachedPool(4, 2);
    thCounter.JoinPool();
    EXPECT_EQ(thCounter.GetPoolNumOfThreads(), 2);
    EXPECT_EQ(thCounter.m_nPooledTasks.load(), 12);
}

/******************************************************************************
 * @brief A stopped thread must be restartable, and long names must be cut to what the OS
 *      accepts instead of being rejected.
 *
 * @author clayjay3 (claytonraycowen@gmail.com)
 * @date 2026-12-24
 ******************************************************************************/
TEST(AutonomyThreadTests, RestartsAndTruncatesName)
{
    // Run once, then stop.
    CountingThread thCounter(200);
    thCounter.Start();
    thCounter.RequestStop();
    thCounter.Join();
    const int nStoppedCount = thCounter.m_nIterations.load();
    EXPECT_GE(nStoppedCount, 1);
    EXPECT_EQ(thCounter.m_szObservedName, "CountingThreadL");

    // Start again and check that it iterates again.
    thCounter.Start();
    thCounter.RequestStop();
    thCounter.Join();
    EXPECT_GT(thCounter.m_nIterations.load(), nStoppedCount);
}
