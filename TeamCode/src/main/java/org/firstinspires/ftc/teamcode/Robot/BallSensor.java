package org.firstinspires.ftc.teamcode.Robot;

import static org.firstinspires.ftc.teamcode.TelemetryConfig.DEBUG_BALL_SENSOR;
import static org.firstinspires.ftc.teamcode.TelemetryConfig.SHOW_DEBUG_ALL;

import androidx.annotation.Size;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLoggable;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLogger;

/**
 * Manages a single REV Color Sensor V3 for ball detection and color identification.
 */
@Config // Annotation to make this class tunable via FTC Dashboard
public class BallSensor implements BufferedDataLoggable
{

    private static final double HSV_CONST = 60.0;
    private static double PRESENCE_HUE_MIN = 30;

    /**
     * Enum to represent the detected color of a ball.
     */
    public enum BallColor
    {
        GREEN,
        PURPLE,
        NONE // Used when no ball is detected
    }

    private NormalizedColorSensor colorSensor = null;
    private Telemetry telemetry = null;
    private String sensorName = null;

    // --- Tunable Constants via FTC Dashboard ---

    public static int GREEN_HUE_MIN = 90;
    public static int GREEN_HUE_MAX = 175;
    public static int PURPLE_HUE_MIN = 185;
    public static int PURPLE_HUE_MAX = 295;


    public static double[] PRESENCE_DISTANCES = {3.8, 3.8};
    public int id = 0;

    public static final float GAIN = 2.0f;
    private final double[] hsv = new double[3];
    // --- Cached Hardware Values ---
    private NormalizedRGBA colors = null;
    private double distanceCm = 0.0;
    private BallColor detectedColor = BallColor.NONE;
    private BufferedDataLogger.Field presenceLog;
    private BufferedDataLogger.Field colorLog;
    private BufferedDataLogger.Field distanceLog;
    private BufferedDataLogger.Field hueLog;
    private BufferedDataLogger.Field saturationLog;
    private BufferedDataLogger.Field valueLog;

    public void init(HardwareMap hwMap, Telemetry telem, String sensorName, int id)
    {
        telemetry = telem;
        this.sensorName = sensorName;
        this.id = id;
        try
        {
            colorSensor = hwMap.get(NormalizedColorSensor.class, sensorName);
            colorSensor.setGain(GAIN);
        }
        catch (RuntimeException e)
        {
            telemetry.addData("Error", "Could not find BallSensor: " + sensorName);
        }
    }

    @Override
    public void registerLogFields(BufferedDataLogger logger)
    {
        String prefix = sensorName == null ? "ball_sensor_" + id : sensorName;
        presenceLog = logger.registerField(prefix + "_present");
        colorLog = logger.registerField(prefix + "_color");
        distanceLog = logger.registerField(prefix + "_distance_cm");
        hueLog = logger.registerField(prefix + "_hue");
        saturationLog = logger.registerField(prefix + "_saturation");
        valueLog = logger.registerField(prefix + "_value");
    }

    @Override
    public void logData(BufferedDataLogger logger)
    {
        logger.set(presenceLog, isBallPresent() ? 1.0 : 0.0);
        logger.set(colorLog, detectedColor.ordinal());
        logger.set(distanceLog, distanceCm);
        logger.set(hueLog, hsv[0]);
        logger.set(saturationLog, hsv[1]);
        logger.set(valueLog, hsv[2]);
    }

    /**
     * Reads sensor values and determines ball color. Call this once per loop.
     */
    public void update()
    {
        // Refactored to have a single exit point
        if (null != colorSensor)
        {
            // 1. Cache hardware reads
            colors = colorSensor.getNormalizedColors();
            updateColorsToHSV();
            if (colorSensor instanceof DistanceSensor)
            {
                distanceCm = ((DistanceSensor) colorSensor).getDistance(DistanceUnit.CM);
            }

            // Re-apply gain in the loop in case it's changed from the dashboard
            //colorSensor.setGain(GAIN);

            // 2. Determine presence and color

            if (isBallPresentInternal())
            {
                if (isBallColorHSV(BallColor.PURPLE))
                {
                    detectedColor = BallColor.PURPLE;
                }
                else if (3 > id)
                {
                    detectedColor = BallColor.GREEN;
                }
                else
                {
                    if (isBallColorHSV(BallColor.GREEN))
                    {
                        detectedColor = BallColor.GREEN;
                    }
                    else
                    {
                        detectedColor = BallColor.NONE;
                    }
                }
            }
            else
            {
                detectedColor = BallColor.NONE;
            }

            // 3. Telemetry (optional, for tuning)
            addTelemetry(); // Good to have this on during tuning sessions
        }
        else
        {
            telemetry.addData(sensorName + " Not initialized", 0);
        }
    }

    /**
     * Returns the color of the ball detected during the last update().
     */
    BallColor getDetectedColor()
    {
        return detectedColor;
    }

    /**
     * Returns true if a ball was detected during the last update().
     */
    public boolean isBallPresent()
    {
        return BallColor.NONE != detectedColor;
    }

    // --- Internal Helper Methods ---

    private boolean isBallPresentInternal()
    {
        return distanceCm < PRESENCE_DISTANCES[id] && hsv[0] >= PRESENCE_HUE_MIN;
    }

    private boolean isBallColorHSV(BallColor ballColor)
    {
        boolean isBallColor = false;
        switch (ballColor)
        {
            case GREEN:
                isBallColor = (GREEN_HUE_MIN <= hsv[0]) && (GREEN_HUE_MAX >= hsv[0]);
                break;
            case PURPLE:
                isBallColor = (PURPLE_HUE_MIN <= hsv[0]) && (PURPLE_HUE_MAX >= hsv[0]);
                break;
            case NONE:
                isBallColor = !isBallPresentInternal();
                break;
        }
        return isBallColor;

    }

    private static void colorToHSV(float red, float green, float blue, @Size(3L) double[] hsv)
    {
        double greenBlueMax = Math.max(green, blue);
        double colorMax = Math.max(red, greenBlueMax);
        double greenBlueMin = Math.min(green, blue);
        double colorMin = Math.min(red, greenBlueMin);
        double delta = colorMax - colorMin;
        double hue = 0;
        double saturation;
        double value = colorMax;

        if (0 == delta)
        {
            hue = 0;
        }
        else if (colorMax == red)
        {
            hue = (HSV_CONST * ((((green - blue) / delta)) % 6.0));
        }
        else if (colorMax == green)
        {
            hue = (HSV_CONST * ((((blue - red) / delta)) + 2.0));
        }
        else if (colorMax == blue)
        {
            hue = (HSV_CONST * ((((red - green) / delta)) + 4.0));
        }
        saturation = 0 == colorMax ? 0 : (delta / colorMax);
        hsv[0] = hue;
        hsv[1] = saturation;
        hsv[2] = value;
    }

    private double[] updateColorsToHSV()
    {
        colorToHSV(colors.red, colors.green, colors.blue, hsv);
        return hsv;
    }

    /**
     * Call this from update() to see live sensor values for tuning.
     */

    void addTelemetry()
    {
        if (DEBUG_BALL_SENSOR || SHOW_DEBUG_ALL)
        {
            telemetry.addData("--- Sensor ---", sensorName);
            telemetry.addData(
                    "Detected",
                    "%s (Dist: %.2f cm, Hue: %.4f, Sat: %.4f, Val: %.4f, Alpha: %.4f)",
                    detectedColor, distanceCm, hsv[0], hsv[1], hsv[2], colors.alpha);
            //telemetry.addData("R | G | B", String.format("%.3f | %.3f | %.3f", colors.red, colors.green, colors.blue));
            //telemetry.addData("H | S | V", String.format("%.3f | %.3f | %.3f", hsv[0], hsv[1],hsv[2]));
            //telemetry.addData("Tunable Gain", GAIN);
        }
    }
}
