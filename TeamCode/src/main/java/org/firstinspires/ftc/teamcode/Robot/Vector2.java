package org.firstinspires.ftc.teamcode.Robot;

/** Library-independent point/vector in field coordinates, in inches. */
public final class Vector2 {
    public final double x;
    public final double y;
    public Vector2(double x, double y) { this.x = x; this.y = y; }
    public Vector2 plus(Vector2 other) { return new Vector2(x + other.x, y + other.y); }
    public Vector2 minus(Vector2 other) { return new Vector2(x - other.x, y - other.y); }
    public Vector2 times(double scale) { return new Vector2(x * scale, y * scale); }
    public double norm() { return Math.hypot(x, y); }
    public double dot(Vector2 other) { return x * other.x + y * other.y; }
}
