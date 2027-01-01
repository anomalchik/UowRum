package org.uowrum.app;

/** Exposure of one photograph: the least ISO that keeps the brightness. Needs nothing of Android, so that a computer can test it. */
final class Shutter {
    static final double LONGEST=1/40.,SHORTEST=.008; // seconds
    private static final double SHARP=3; // pixels a photograph may be smeared by
    final double seconds;
    final int iso,boost; // of the sensor; percent, brightening after the sensor

    private Shutter(double seconds,int iso,int boost) { this.seconds=seconds;this.iso=iso;this.boost=boost; }
    /** As files and the screen name it. */
    int total() { return (int)Math.round(iso*(boost/100.)); }

    /**
     * light: seconds times ISO that give the right brightness; moving: pixels per second;
     * flicker: frequency of the mains seen in the light, zero without it.
     */
    static Shutter plan(double light,double moving,int flicker,int least,int most,int boostMost) {
        double time=Math.min(LONGEST,Math.max(SHORTEST,SHARP/Math.max(1,moving)));
        // Brightening after the sensor is the last resort.
        time=Math.min(LONGEST,Math.max(time,light/most));
        time=Math.min(time,light/least);
        if (flicker>0) {
            // Lamps blink twice in a period: other times would leave stripes.
            double blink=.5/flicker;
            if (time>=blink) time=Math.floor(time/blink+1e-6)*blink;
        }
        double wanted=light/time;
        int iso=(int)Math.max(least,Math.min(most,Math.round(wanted)));
        return new Shutter(time,iso,(int)Math.max(100,Math.min(Math.max(100,boostMost),Math.round(100*wanted/iso))));
    }
}
