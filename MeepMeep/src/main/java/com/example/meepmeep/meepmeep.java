package com.example.meepmeep;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;
import java.awt.image.BufferedImage;
import java.io.File;
import java.io.IOException;
import javax.imageio.ImageIO;

public class meepmeep {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(650); // 650

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(80, 65, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(62, -14, Math.toRadians(270)))
                .waitSeconds(1.5)
                .waitSeconds(2.5)
                .strafeToLinearHeading(new Vector2d(62, -62), Math.toRadians(270))
                .waitSeconds(0.5)
                .waitSeconds(0.5)

//              the old pathing
//                .setTangent(Math.toRadians(90))
//                .splineToSplineHeading(new Pose2d(38, -13, Math.toRadians(180)), Math.toRadians(180))
//                .splineToSplineHeading(new Pose2d(-55, -13, Math.toRadians(180)), Math.toRadians(180))
//                                .waitSeconds(3)

                // the debatably better new pathing
                .setTangent(Math.toRadians(170))
//                .splineToSplineHeading(new Pose2d(0, -45, Math.toRadians(180)), Math.toRadians(180))
//                .splineToSplineHeading(new Pose2d(-55, -25, Math.toRadians(180)), Math.toRadians(150))
                .waitSeconds(3)

                .strafeToLinearHeading(new Vector2d(-60,-25), Math.toRadians(180))
                .waitSeconds(4)
                .strafeToLinearHeading(new Vector2d(23,-60), Math.toRadians(270))
                .waitSeconds(3)
                .strafeToLinearHeading(new Vector2d(50,-50), Math.toRadians(270))
                .waitSeconds(2.5)
                .strafeToLinearHeading(new Vector2d(-20,-57), Math.toRadians(90))


                .build());

        BufferedImage img = null;
        try {
            img = ImageIO.read(new File("MeepMeep/field.png"));
        } catch (IOException e) {
            e.printStackTrace();
        }

        meepMeep.setBackground(img)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}
