package org.firstinspires.ftc.team2844global.vision;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Scalar;

@Configurable
@Config
public class ProcessorFactory {
    ColorBlobLocatorProcessor.Builder processor;
    public static double MIN_AREA = 700;
    public static double MAX_AREA = 50000;

    public static double MIN_CIRCULAR = 0.5;
    public static double MAX_CIRCULAR = 1.0;

    public static double MIN_ASPECT = 1.0;
    public static double MAX_ASPECT = 2.5;
    public ProcessorFactory(boolean testing){
        processor = new ColorBlobLocatorProcessor.Builder()
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asUnityCenterCoordinates(-1, 1.0, 1, -1))
                .setBlurSize(3)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.OPENING)
                .setErodeSize(5)
                .setDilateSize(3)
                .setDrawContours(testing)
                .setBoxFitColor(Color.GREEN)
                .setRoiColor(Color.WHITE);
    }

    public ColorBlobLocatorProcessor getRedProcessor(){
        ColorBlobLocatorProcessor red = processor
                .setTargetColorRange(new ColorRange(ColorSpace.YCrCb,
                        new Scalar(GlobalConstants.MIN_RED_Y, GlobalConstants.MIN_RED_Cr, GlobalConstants.MIN_RED_Cb),
                        new Scalar(GlobalConstants.MAX_RED_Y, GlobalConstants.MAX_RED_Cr, GlobalConstants.MAX_RED_Cb)))
                .setContourColor(Color.RED)
                .build();
        red = addAllFilters(red);
        return red;
    }

    public ColorBlobLocatorProcessor getBlueProcessor(){
        ColorBlobLocatorProcessor blue = processor
                .setTargetColorRange(new ColorRange(ColorSpace.YCrCb,
                        new Scalar(GlobalConstants.MIN_BLUE_Y, GlobalConstants.MIN_BLUE_Cr, GlobalConstants.MIN_BLUE_Cb),
                        new Scalar(GlobalConstants.MAX_BLUE_Y, GlobalConstants.MAX_BLUE_Cr, GlobalConstants.MAX_BLUE_Cb)))
                .setContourColor(Color.BLUE)
                .build();
        blue = addAllFilters(blue);
        return blue;
    }

    public ColorBlobLocatorProcessor getYellowProcessor(){
        ColorBlobLocatorProcessor yellow = processor
                .setTargetColorRange(new ColorRange(ColorSpace.YCrCb,
                        new Scalar(GlobalConstants.MIN_YELLOW_Y, GlobalConstants.MIN_YELLOW_Cr, GlobalConstants.MIN_YELLOW_Cb),
                        new Scalar(GlobalConstants.MAX_YELLOW_Y, GlobalConstants.MAX_YELLOW_Cr, GlobalConstants.MAX_YELLOW_Cb)))
                .setContourColor(Color.YELLOW)
                .build();
        yellow = addAllFilters(yellow);
        return yellow;
    }

    public ColorBlobLocatorProcessor addAllFilters(ColorBlobLocatorProcessor process){
        process.addFilter(new ColorBlobLocatorProcessor.BlobFilter(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                MIN_AREA,
                MAX_AREA
        ));
        process.addFilter(new ColorBlobLocatorProcessor.BlobFilter(
                ColorBlobLocatorProcessor.BlobCriteria.BY_ASPECT_RATIO,
                MIN_ASPECT,
                MAX_ASPECT
        ));
        process.addFilter(new ColorBlobLocatorProcessor.BlobFilter(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY,
                MIN_CIRCULAR,
                MAX_CIRCULAR
        ));
        return process;
    }
}
