
import csv
import os
import matplotlib.pyplot as plt

SUMMARY_FILE = "results/experiment_summary.csv"


def load_experiments():

    if not os.path.exists(SUMMARY_FILE):
        print("No experiment results found.")
        return []

    with open(SUMMARY_FILE, "r", newline="", encoding="utf-8") as file:
        reader = csv.DictReader(file)
        return list(reader)


def compare_experiments():

    experiments = load_experiments()

    if len(experiments) < 2:
        print("Please export at least 2 experiments first.")
        return

    print("\n========== EXPERIMENT COMPARISON ==========\n")

    for experiment in experiments:

        print("Experiment:", experiment["Experiment"])
        print("Forklift speed:", experiment["Forklift Speed"])
        print("Completion rate:", experiment["Completion Rate (%)"], "%")
        print("Collisions:", experiment["Collision Events"])
        print("CBS recoveries:", experiment["CBS Recoveries"])
        print("Fleet distance:", experiment["Fleet Distance (pixels)"])
        print("Average time:", experiment["Average Completion Time (seconds)"])
        print("-------------------------------------------")

    labels = [
        "Speed " + row["Forklift Speed"]
        for row in experiments
    ]

    completion = [
        float(row["Completion Rate (%)"])
        for row in experiments
    ]

    collisions = [
        int(row["Collision Events"])
        for row in experiments
    ]

    distances = [
        float(row["Fleet Distance (pixels)"])
        for row in experiments
    ]

    os.makedirs("results", exist_ok=True)

    # Completion rate chart
    plt.figure(figsize=(9, 5))
    plt.bar(labels, completion)
    plt.title("AMR Task Completion Comparison")
    plt.xlabel("Experiment")
    plt.ylabel("Completion Rate (%)")
    plt.ylim(0, 105)
    plt.tight_layout()
    plt.savefig("results/completion_comparison.png")
    plt.show()

    # Collision chart
    plt.figure(figsize=(9, 5))
    plt.bar(labels, collisions)
    plt.title("Collision Event Comparison")
    plt.xlabel("Experiment")
    plt.ylabel("Collision Events")
    plt.tight_layout()
    plt.savefig("results/collision_comparison.png")
    plt.show()

    # Distance chart
    plt.figure(figsize=(9, 5))
    plt.bar(labels, distances)
    plt.title("Fleet Distance Comparison")
    plt.xlabel("Experiment")
    plt.ylabel("Distance (pixels)")
    plt.tight_layout()
    plt.savefig("results/distance_comparison.png")
    plt.show()

    print("\nComparison charts saved in results/")


if __name__ == "__main__":
    compare_experiments()
