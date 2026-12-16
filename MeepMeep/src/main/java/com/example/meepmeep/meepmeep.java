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
        MeepMeep meepMeep = new MeepMeep(650);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(62, -14, Math.toRadians(270)))
                        .waitSeconds(4.5)
                        .strafeToLinearHeading(new Vector2d(62, -59), Math.toRadians(270))
                        .waitSeconds(0.5)
                        .setTangent(Math.toRadians(110))
                        .splineToConstantHeading(new Vector2d(38, -10), Math.toRadians(180))
                        .splineToConstantHeading(new Vector2d(-48, -10), Math.toRadians(180))

                        .waitSeconds(3)
                        .strafeToLinearHeading(new Vector2d(-48, -20), Math.toRadians(180))
                        .strafeToLinearHeading(new Vector2d(-56, -20), Math.toRadians(180))

                        .waitSeconds(3)

                        .strafeToLinearHeading(new Vector2d(-48, -20), Math.toRadians(180))
                        .strafeToLinearHeading(new Vector2d(-48, -10), Math.toRadians(270))

                        .waitSeconds(3)

                        .strafeToLinearHeading(new Vector2d(-22, -58), Math.toRadians(90))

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
