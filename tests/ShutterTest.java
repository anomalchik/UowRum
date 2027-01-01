package org.uowrum.app;

public final class ShutterTest {
    private static void require(boolean ok,String what) { if (!ok) throw new AssertionError(what); }
    public static void main(String[] args) {
        for (int flicker:new int[]{0,50,60}) for (double moving:new double[]{0,60,300,2000}) for (double light=.01;light<600;light*=1.3) {
            Shutter s=Shutter.plan(light,moving,flicker,100,6400,400);
            String at=light+" "+moving+" "+flicker+": "+s.seconds+" "+s.iso+" "+s.boost;
            require(s.seconds<=1/40.+1e-9,"longer than 1/40, "+at);
            require(s.iso>=100 && s.iso<=6400 && s.boost>=100 && s.boost<=400,"limits, "+at);
            require(s.boost==100 || s.iso==6400,"the sensor comes first, "+at);
            if (light/s.seconds<=6400*4*.99) require(Math.abs(s.seconds*s.iso*s.boost/100/light-1)<.02,"brightness, "+at);
            if (flicker>0 && s.seconds>=.5/flicker) require(Math.abs(Math.IEEEremainder(s.seconds,.5/flicker))<1e-9,"stripes, "+at);
        }
        Shutter calm=Shutter.plan(10,0,0,100,6400,400),lamp=Shutter.plan(10,0,50,100,6400,400),hand=Shutter.plan(10,300,0,100,6400,400);
        require(Math.abs(calm.seconds-1/40.)<1e-9 && calm.iso==400,"a still phone needs the least ISO");
        require(Math.abs(lamp.seconds-1/50.)<1e-9 && lamp.iso==500,"no stripes under lamps");
        require(Math.abs(hand.seconds-.01)<1e-9 && hand.iso==1000,"a moving phone needs a shorter time");
        Shutter sun=Shutter.plan(.1,0,50,100,6400,400);
        require(Math.abs(sun.seconds-.001)<1e-9 && sun.iso==100,"the least ISO in the sun");
        Shutter night=Shutter.plan(1/25.*6400,0,0,100,6400,400);
        require(night.iso==6400 && night.boost==160 && night.total()==10240,"the brightness stays in the dark");
    }
}
