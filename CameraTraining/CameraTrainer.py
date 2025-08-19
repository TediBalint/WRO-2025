# generate_cpp_weights.py
import pandas as pd
import numpy as np
from sklearn.preprocessing import PolynomialFeatures
from sklearn.linear_model import LogisticRegression

# -------------------------
# Load CSV data
# -------------------------
data_file = "CameraTraining/data.csv"  # Replace with your CSV path
df = pd.read_csv(data_file, sep=";")

features = ["left_count", "right_count", "purple_count", "loop_count", "left_sum", "right_sum"]
X = df[features]
y = df["pred_y"]

# -------------------------
# Compute normalization (mean/std)
# -------------------------
mean = X.mean().values
stddev = X.std().values
X_norm = (X - mean) / stddev

# -------------------------
# Polynomial features
# -------------------------
poly = PolynomialFeatures(degree=2, interaction_only=False, include_bias=False)
X_poly = poly.fit_transform(X_norm)

feature_names = poly.get_feature_names_out(features)

linear_indices = [i for i, n in enumerate(feature_names) if "*" not in n]
interaction_indices = [i for i, n in enumerate(feature_names) if "*" in n]
squared_indices = [i for i, n in enumerate(feature_names) if n.count("*") == 0 and n in [f"{f}^2" for f in features]]

# -------------------------
# Train logistic regression
# -------------------------
model = LogisticRegression(max_iter=10000)
model.fit(X_poly, y)
coef = model.coef_[0]
bias = model.intercept_[0]

weights_linear = [coef[i] for i in linear_indices]
weights_interaction = [coef[i] for i in interaction_indices]
weights_squared = [coef[i] for i in squared_indices]

# -------------------------
# Helper to convert list to C++ vector string
# -------------------------
def cpp_vector(lst):
    return "{" + ", ".join(f"{v:.6f}" for v in lst) + "}"

# -------------------------
# Print strings for CameraProcessor.h
# -------------------------
print(f"const std::vector<double> mean = {cpp_vector(mean)};")
print(f"const std::vector<double> stddev = {cpp_vector(stddev)};")
print(f"const std::vector<double> weights_linear = {cpp_vector(weights_linear)};")
print(f"const std::vector<double> weights_interaction = {cpp_vector(weights_interaction)};")
print(f"const std::vector<double> weights_squared = {cpp_vector(weights_squared)};")
print(f"const double bias = {bias:.6f};")
