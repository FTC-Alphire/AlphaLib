package com.alphire.alphalib.drive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.lang.reflect.Proxy;

/**
 * Lightweight {@link DcMotorEx} fake backed by a dynamic proxy for JVM unit tests.
 */
public final class FakeDcMotorEx {

    public double power;
    public int currentPosition;
    public DcMotorSimple.Direction direction;
    public DcMotor.ZeroPowerBehavior zeroPowerBehavior;
    public DcMotor.RunMode mode;

    private final DcMotorEx proxy;

    public FakeDcMotorEx() {
        this.proxy = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class},
                (obj, method, args) -> {
                    String name = method.getName();
                    if ("setPower".equals(name) && args != null && args.length == 1) {
                        power = (Double) args[0];
                        return null;
                    }
                    if ("getPower".equals(name)) {
                        return power;
                    }
                    if ("getCurrentPosition".equals(name)) {
                        return currentPosition;
                    }
                    if ("setDirection".equals(name) && args != null && args.length == 1) {
                        direction = (DcMotorSimple.Direction) args[0];
                        return null;
                    }
                    if ("getDirection".equals(name)) {
                        return direction;
                    }
                    if ("setZeroPowerBehavior".equals(name) && args != null && args.length == 1) {
                        zeroPowerBehavior = (DcMotor.ZeroPowerBehavior) args[0];
                        return null;
                    }
                    if ("getZeroPowerBehavior".equals(name)) {
                        return zeroPowerBehavior;
                    }
                    if ("setMode".equals(name) && args != null && args.length == 1) {
                        mode = (DcMotor.RunMode) args[0];
                        return null;
                    }
                    if ("getMode".equals(name)) {
                        return mode;
                    }
                    Class<?> ret = method.getReturnType();
                    if (ret == boolean.class) {
                        return false;
                    }
                    if (ret == int.class) {
                        return 0;
                    }
                    if (ret == long.class) {
                        return 0L;
                    }
                    if (ret == double.class) {
                        return 0.0;
                    }
                    if (ret == float.class) {
                        return 0.0f;
                    }
                    return null;
                }
        );
    }

    public DcMotorEx motor() {
        return proxy;
    }
}
