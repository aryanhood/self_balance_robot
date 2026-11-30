import { fireEvent, render, screen } from "@testing-library/react";
import { describe, expect, it } from "vitest";
import App from "./App";

describe("Upright Self-Balancing Lab", () => {
  it("renders side-by-side race, switches to sandbox and 6-second lab test", () => {
    render(<App />);
    expect(screen.getByText("Upright")).toBeInTheDocument();
    expect(screen.getByText("Classic PID Controller")).toBeInTheDocument();
    expect(screen.getByText("Optimal LQR Controller")).toBeInTheDocument();

    fireEvent.click(screen.getByRole("button", { name: /Push Left/i }));

    fireEvent.click(screen.getByRole("button", { name: /Interactive Sandbox/i }));
    expect(screen.getByText(/Tune Controller Behavior/i)).toBeInTheDocument();

    fireEvent.click(screen.getByRole("button", { name: /6-Second Lab Test/i }));
    expect(screen.getByText(/6-Second Disturbance Benchmark/i)).toBeInTheDocument();
    expect(screen.getByText(/-37\.0%/)).toBeInTheDocument();
    expect(screen.getByText(/-32\.0%/)).toBeInTheDocument();
  });
});
