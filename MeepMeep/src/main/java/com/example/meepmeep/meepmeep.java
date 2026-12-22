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
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(62, -14, Math.toRadians(270)))
                .waitSeconds(1.5)
                .waitSeconds(3)
                .strafeToLinearHeading(new Vector2d(62, -59), Math.toRadians(270))
                .waitSeconds(0.5)
                .waitSeconds(0.5)
                .strafeToLinearHeading(new Vector2d(50,-10), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-50, -10), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-50, -23), Math.toRadians(180))
                .waitSeconds(3)
                .strafeToLinearHeading(new Vector2d(-56,-23), Math.toRadians(180))
                .waitSeconds(4)
//                .strafeToLinearHeading(new Vector2d(-36,-50), Math.toRadians(180))
//                .strafeToLinearHeading(new Vector2d(27,-56), Math.toRadians(270))
//                .waitSeconds(4)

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
