package frc.robot.subsystems;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LEDSubsystem extends SubsystemBase {
    private final AddressableLED led;
    private final AddressableLEDBuffer ledBuffer;
    private int rainbowFirstPixelHue = 0;
    public LEDMode currentMode = LEDMode.RAINBOW;
    private double brightness = 0.1; // Default brightness (1.0 = full brightness)
    
    private double gradientShift = 0.0;

    public enum LEDMode {
        RAINBOW, ENABLED, INTAKING, SHOOTING, CLIMBMAX, CLIMBUP, CLIMBDOWN
    }
    
    public LEDSubsystem(int pwmPort, int length) {
        led = new AddressableLED(pwmPort);
        ledBuffer = new AddressableLEDBuffer(length);
        led.setLength(ledBuffer.getLength());
        led.setData(ledBuffer);
        led.start();
    }
    
    public void setMode(LEDMode mode) {
        currentMode = mode;
    }
    
    public void setBrightness(double brightness) {
        this.brightness = Math.max(0.0, Math.min(1.0, brightness)); // Clamp between 0 and 1
    }
    
    @Override
    public void periodic() {
        switch (currentMode) {
            case CLIMBUP:
                setColor(255,0,100);
                break;

            case CLIMBDOWN:
                setColor(255,100,0);
                break;

            case CLIMBMAX:
                setColor(255,0,0);
                break;
            case ENABLED:
                animateYellowGreen(); // Yellow and Green
                break;
            case INTAKING:
                setColor(0, 255, 0); // Solid Green
                break;
            case SHOOTING:
                setColor(255, 255, 0); // Solid Yellow
                break;
            case RAINBOW:

            default:
                rainbow(); // Rainbow when disabled
                break;
        }
    }
    
    private void setColor(int r, int g, int b) {
        int scaledR = (int) (r * brightness);
        int scaledG = (int) (g * brightness);
        int scaledB = (int) (b * brightness);
        
        for (int i = 0; i < ledBuffer.getLength(); i++) {
            ledBuffer.setRGB(i, scaledR, scaledG, scaledB);
        }
        led.setData(ledBuffer);
    }
    
    // 0=red, 15=orange, 30=yellow, 60=green, 100=blue, 
    private void animateYellowGreen() {
        int segmentLength = 5; // Number of LEDs per color segment
        int darkPixelSpacing = segmentLength + 1; // Total segment length including dark pixel
        int shiftOffset = (rainbowFirstPixelHue / 5) % 12; // Controls smooth movement
    
        for (int i = 0; i < ledBuffer.getLength(); i++) {
            int shiftedIndex = (i + shiftOffset) % (darkPixelSpacing); // Ensure entire pattern moves
    
            if (shiftedIndex == segmentLength) {
                // Set dark separator pixel
                ledBuffer.setHSV(i, 0, 0, 0); // Off pixel
            } else {
                // Determine color of the current segment (alternating yellow/green)
                int segment = (i + shiftOffset) / darkPixelSpacing; // Shift segment correctly
                int hue = (segment % 2 == 0) ? 28 : 55; // Yellow (28) and Green (55)
                ledBuffer.setHSV(i, hue, 255, (int) (128 * brightness)); // Apply brightness scaling
            }
        }
    
        rainbowFirstPixelHue += 2; // Adjust speed of movement
        rainbowFirstPixelHue %= darkPixelSpacing * 10; // Keep looping smoothly
        led.setData(ledBuffer);
    }
    
    
    private void rainbow() {
        for (int i = 0; i < ledBuffer.getLength(); i++) {
            int hue = (rainbowFirstPixelHue + (i * 180 / ledBuffer.getLength())) % 180;
            ledBuffer.setHSV(i, hue, 255, (int) (128 * brightness)); // Adjust brightness
        }
        rainbowFirstPixelHue += 3;
        rainbowFirstPixelHue %= 180;
        led.setData(ledBuffer);
    }
}