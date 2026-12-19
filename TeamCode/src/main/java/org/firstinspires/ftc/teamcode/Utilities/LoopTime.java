package org.firstinspires.ftc.teamcode.Utilities;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class LoopTime
{
    ElapsedTime loopTimer = new ElapsedTime(ElapsedTime.MILLIS_IN_NANO);
    MovingAverageFilter loopTimeFilter = new MovingAverageFilter(10);
    public static double LOOP_TIME = 0.04;
    public double lastRawSeconds;

    public void init()
    {
        loopTimer.reset();
    }

    public void update()
    {
        lastRawSeconds = loopTimer.seconds();
        LOOP_TIME = loopTimeFilter.addValue(lastRawSeconds);
        loopTimer.reset();
    }

    public void reset()
    {
        loopTimer.reset();
        loopTimeFilter.reset();
        LOOP_TIME = 0.04;
        lastRawSeconds = 0.0;
    }
}
