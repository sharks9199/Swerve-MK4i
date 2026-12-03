package frc.robot.sharks.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class VisionRawDetectionsTest {

    @Test
    void parsesValidRawDetectionsArray() {
        double[] raw = {
            0, -12.5, 1.0, 3.4, 0, 0, 0, 0, 0, 0, 0, 0,
            1, 8.25, -2.0, 6.8, 1, 2, 3, 4, 5, 6, 7, 8
        };

        var detections = Vision.parseRawDetections(raw);

        assertEquals(2, detections.length);
        assertEquals(0, detections[0].classId);
        assertEquals(-12.5, detections[0].txnc, 1e-9);
        assertEquals(3.4, detections[0].ta, 1e-9);
        assertEquals(1, detections[1].classId);
        assertEquals(8.25, detections[1].txnc, 1e-9);
        assertEquals(6.8, detections[1].ta, 1e-9);
    }

    @Test
    void returnsEmptyArrayForEmptyOrMalformedInput() {
        assertEquals(0, Vision.parseRawDetections(null).length);
        assertEquals(0, Vision.parseRawDetections(new double[0]).length);
        assertEquals(0, Vision.parseRawDetections(new double[] {0, 1, 2}).length);
    }
}
