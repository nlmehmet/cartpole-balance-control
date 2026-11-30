"""Render the existing LQR simulation as a GIF; imports do not run it."""
import argparse
import numpy as np

if __package__:
    from .controllers import LQR
    from .dynamics import Params
    from .simulate import simulate
    from .output_paths import prepare_output
else:
    from controllers import LQR
    from dynamics import Params
    from simulate import simulate
    from output_paths import prepare_output


def render(output_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    p = Params()
    t, S, U, _ = simulate(LQR(p), [0, 0, np.deg2rad(20), 0], p, T=6, dt=0.005, push=(3.0, 0.2, 15.0))

    step = 6  # her 6. adımı çiz (~33 kare/sn)
    frames = range(0, len(t), step)

    fig, ax = plt.subplots(figsize=(7, 3.2))
    ax.set(xlim=(-2.6, 2.6), ylim=(-0.3, 0.9), aspect="equal", yticks=[])
    ax.axhline(0, color="k", lw=1)
    cart = plt.Rectangle((-0.2, 0), 0.4, 0.15, color="tab:blue")
    ax.add_patch(cart)
    rod, = ax.plot([], [], "-", color="tab:red", lw=3)
    bob, = ax.plot([], [], "o", color="tab:red", ms=10)
    title = ax.set_title("")


    def draw(i):
        x, th = S[i, 0], S[i, 2]
        cart.set_x(x - 0.2)
        px, py = x + p.l * np.sin(th), 0.15 + p.l * np.cos(th)
        rod.set_data([x, px], [0.15, py])
        bob.set_data([px], [py])
        title.set_text(f"LQR  t={t[i]:.1f}s  açı={np.rad2deg(th):+.1f}°" + ("  (itme!)" if 3.0 <= t[i] < 3.2 else ""))
        return cart, rod, bob, title


    FuncAnimation(fig, draw, frames=frames, blit=False).save(output_dir / "lqr_balance.gif", writer=PillowWriter(fps=30))
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Render an LQR cart-pole GIF.")
    parser.add_argument("--output-dir", default="runs")
    args = parser.parse_args(argv)
    try:
        output_dir = prepare_output(args.output_dir, ("lqr_balance.gif",))
    except (FileExistsError, OSError) as exc:
        parser.error(str(exc))
    render(output_dir)
    print("Saved animation to", output_dir)


if __name__ == "__main__":
    main()
