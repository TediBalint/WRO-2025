import pandas as pd
import numpy as np
from sklearn.preprocessing import PolynomialFeatures
from sklearn.linear_model import LogisticRegression
import re

def train_and_generate_weights(data_file="CameraTrainer/data.csv"):
    df = pd.read_csv(data_file, sep=";")

    features = ["left_count", "right_count", "purple_count", "loop_count", "left_sum", "right_sum"]
    X = df[features]
    y = df["y"]

    mean = X.mean().values
    stddev = X.std().values
    X_norm = (X - mean) / stddev

    poly = PolynomialFeatures(degree=2, interaction_only=False, include_bias=False)
    X_poly = poly.fit_transform(X_norm)
    feature_names = poly.get_feature_names_out(features)

    linear_indices = [i for i, n in enumerate(feature_names) if "*" not in n and "^2" not in n]
    interaction_indices = [i for i, n in enumerate(feature_names) if "*" in n]
    squared_indices = [i for i, n in enumerate(feature_names) if "^2" in n or n in features]

    model = LogisticRegression(max_iter=1000)
    model.fit(X_poly, y)
    coef = model.coef_[0]
    bias = model.intercept_[0]

    weights_linear = [coef[i] for i in linear_indices]
    weights_interaction = [coef[i] for i in interaction_indices]
    weights_squared = [coef[i] for i in squared_indices]

    def cpp_vector(lst):
        return "{" + ", ".join(f"{v:.6f}" for v in lst) + "}"

    print(f"const std::vector<double> mean = {cpp_vector(mean)};")
    print(f"const std::vector<double> stddev = {cpp_vector(stddev)};")
    print(f"const std::vector<double> weights_linear = {cpp_vector(weights_linear)};")
    print(f"const std::vector<double> weights_interaction = {cpp_vector(weights_interaction)};")
    print(f"const std::vector<double> weights_squared = {cpp_vector(weights_squared)};")
    print(f"const double bias = {bias:.6f};")

    return mean, stddev, weights_linear, weights_interaction, weights_squared, bias

def update_header_file(header_file="CameraProcessor.h", data_file="data.csv"):
    mean, stddev, weights_linear, weights_interaction, weights_squared, bias = train_and_generate_weights(data_file)

    with open(header_file, "r") as f:
        code = f.read()

    replacements = {
        r"const std::vector<double> mean\s*=\s*\{[^\}]*\};": mean,
        r"const std::vector<double> stddev\s*=\s*\{[^\}]*\};": stddev,
        r"const std::vector<double> weights_linear\s*=\s*\{[^\}]*\};": weights_linear,
        r"const std::vector<double> weights_interaction\s*=\s*\{[^\}]*\};": weights_interaction,
        r"const std::vector<double> weights_squared\s*=\s*\{[^\}]*\};": weights_squared,
        r"const double bias\s*=\s*[^\;]*;": bias
    }

    def cpp_format(val):
        if isinstance(val, list) or isinstance(val, np.ndarray):
            return "{" + ", ".join(f"{v:.6f}" for v in val) + "}"
        else:
            return f"{val:.6f}"

    for pattern, new_val in replacements.items():
        code = re.sub(pattern, lambda m: m.group(0).split('=')[0] + "= " + cpp_format(new_val) + ";", code)

    with open(header_file, "w") as f:
        f.write(code)

    print(f"Updated {header_file} with new weights!")

DATAFILEPATH = "CameraTraining/data.csv"
CAMERAPROCESSORFILEPATH = "src/Robot/CameraProcessor.h"
# train_and_generate_weights(DATAFILEPATH)
update_header_file(CAMERAPROCESSORFILEPATH, DATAFILEPATH)  
