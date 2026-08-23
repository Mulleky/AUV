import numpy as np

from scipy.ndimage import gaussian_filter

from .field_base import ScalarField3D

from .field_utils import (
    create_coordinate_grid,
    create_rng,
    create_subseed,
    generate_gaussian_blob_3d,
    effective_spacing,
    trilinear_interpolate
)


class TemperatureField(ScalarField3D):

    def __init__(
        self,
        world_config,
        temperature_config,
        master_seed
    ):

        self.master_seed = int(master_seed)

        field_seed = create_subseed(
            self.master_seed,
            "temperature"
        )

        super().__init__(
            name="temperature",

            x_min=float(world_config["x_min"]),
            x_max=float(world_config["x_max"]),

            y_min=float(world_config["y_min"]),
            y_max=float(world_config["y_max"]),

            z_min=float(world_config["z_min"]),
            z_max=float(world_config["z_max"]),

            dx=float(world_config["resolution_x"]),
            dy=float(world_config["resolution_y"]),
            dz=float(world_config["resolution_z"]),

            seed=field_seed
        )

        self.config = temperature_config

        self.anomalies = []

        (
            self.x_values,
            self.y_values,
            self.z_values,
            self.X,
            self.Y,
            self.Z
        ) = create_coordinate_grid(

            self.x_min,
            self.x_max,

            self.y_min,
            self.y_max,

            self.z_min,
            self.z_max,

            self.dx,
            self.dy,
            self.dz
        )

        # linspace includes both requested endpoints. The effective spacing can
        # differ slightly from the target resolution when the span is not an
        # exact multiple (notably the terrain-derived z minimum).
        self.dx = effective_spacing(self.x_values)
        self.dy = effective_spacing(self.y_values)
        self.dz = effective_spacing(self.z_values)

        self.terrain_surface = None

    def set_terrain_surface(self, terrain_surface):
        self.terrain_surface = terrain_surface


    # ============================================================
    # BACKGROUND THERMAL STRATIFICATION
    # ============================================================

    def generate_vertical_profile(
        self,
        depth,
        surface_temperature,
        deep_temperature,
        thermocline_depth,
        thermocline_thickness
    ):
        """
        Generate the background vertical temperature profile.

        The profile represents a stratified body of water:

            warm mixed layer
                ->
            thermocline
                ->
            cold deep layer

        A hyperbolic tangent is used to create a smooth transition.

        depth:
            Positive depth below the water surface [m].

        surface_temperature:
            Approximate mixed-layer temperature [degC].

        deep_temperature:
            Approximate deep-water temperature [degC].

        thermocline_depth:
            Depth of the center of the thermocline [m].

        thermocline_thickness:
            Characteristic thickness of the thermocline [m].
        """

        if thermocline_thickness <= 0:
            raise ValueError(
                "thermocline_thickness must be greater than zero."
            )

        if thermocline_depth < 0:
            raise ValueError(
                "thermocline_depth cannot be negative."
            )

        if surface_temperature < deep_temperature:
            raise ValueError(
                "For the current stratified-water model, "
                "surface_temperature should be greater than "
                "deep_temperature."
            )

        temperature_difference = (
            surface_temperature
            - deep_temperature
        )

        profile = (
            deep_temperature
            +
            0.5
            * temperature_difference
            * (
                1.0
                -
                np.tanh(
                    (
                        depth
                        - thermocline_depth
                    )
                    / thermocline_thickness
                )
            )
        )

        return profile


    # ============================================================
    # SMOOTH SPATIAL TEMPERATURE VARIATION
    # ============================================================

    def generate_spatial_variation(
        self,
        rng,
        random_variation,
        horizontal_correlation_length,
        vertical_correlation_length
    ):
        """
        Generate smooth 3D spatial thermal variation.

        Rather than assigning independent noise to every voxel,
        random perturbations are spatially correlated.

        Correlation lengths are specified in physical meters and
        converted into Gaussian-filter widths in voxel units.
        """

        if horizontal_correlation_length <= 0:
            raise ValueError(
                "horizontal_correlation_length must be > 0."
            )

        if vertical_correlation_length <= 0:
            raise ValueError(
                "vertical_correlation_length must be > 0."
            )

        raw_noise = rng.normal(
            loc=0.0,
            scale=1.0,
            size=self.X.shape
        )

        # Convert physical correlation lengths [m]
        # into voxel-space Gaussian standard deviations.
        sigma_x = (
            horizontal_correlation_length
            / self.dx
        )

        sigma_y = (
            horizontal_correlation_length
            / self.dy
        )

        sigma_z = (
            vertical_correlation_length
            / self.dz
        )

        smooth_noise = gaussian_filter(
            raw_noise,
            sigma=(
                sigma_x,
                sigma_y,
                sigma_z
            ),
            mode="reflect"
        )

        # Normalize the random field so that the requested
        # random_variation directly controls its standard deviation.
        standard_deviation = float(
            np.std(smooth_noise)
        )

        if standard_deviation > 0:

            smooth_noise = (
                smooth_noise
                / standard_deviation
            )

        spatial_variation = (
            random_variation
            * smooth_noise
        )

        return spatial_variation


    # ============================================================
    # FIELD GENERATION
    # ============================================================

    def generate(self):

        rng = create_rng(
            self.seed
        )

        # --------------------------------------------------------
        # Load physical-model parameters
        # --------------------------------------------------------

        surface_temperature = float(
            self.config.get(
                "surface_temperature",
                22.0
            )
        )

        deep_temperature = float(
            self.config.get(
                "deep_temperature",
                8.0
            )
        )

        thermocline_depth = float(
            self.config.get(
                "thermocline_depth",
                12.0
            )
        )

        thermocline_thickness = float(
            self.config.get(
                "thermocline_thickness",
                3.0
            )
        )

        random_variation = float(
            self.config.get(
                "random_variation",
                0.3
            )
        )

        horizontal_correlation_length = float(
            self.config.get(
                "horizontal_correlation_length",
                8.0
            )
        )

        vertical_correlation_length = float(
            self.config.get(
                "vertical_correlation_length",
                2.0
            )
        )

        number_of_anomalies = int(
            self.config.get(
                "number_of_anomalies",
                3
            )
        )

        anomaly_amplitude_max = float(
            self.config.get(
                "anomaly_amplitude_max",
                1.0
            )
        )

        anomaly_horizontal_sigma_min = float(
            self.config.get(
                "anomaly_horizontal_sigma_min",
                3.0
            )
        )

        anomaly_horizontal_sigma_max = float(
            self.config.get(
                "anomaly_horizontal_sigma_max",
                10.0
            )
        )

        anomaly_vertical_sigma_min = float(
            self.config.get(
                "anomaly_vertical_sigma_min",
                1.0
            )
        )

        anomaly_vertical_sigma_max = float(
            self.config.get(
                "anomaly_vertical_sigma_max",
                4.0
            )
        )


        # ========================================================
        # 1. PHYSICAL DEPTH
        # ========================================================

        # The simulation uses:
        #
        #     z = 0      surface
        #     z < 0      underwater
        #
        # Therefore physical depth below the surface is:
        #
        #     depth = -z

        depth = -self.Z


        # ========================================================
        # 2. BACKGROUND STRATIFIED WATER COLUMN
        # ========================================================

        values = self.generate_vertical_profile(

            depth=depth,

            surface_temperature=surface_temperature,

            deep_temperature=deep_temperature,

            thermocline_depth=thermocline_depth,

            thermocline_thickness=thermocline_thickness
        )


        # ========================================================
        # 3. SMALL-SCALE SPATIALLY CORRELATED VARIATION
        # ========================================================

        spatial_variation = (
            self.generate_spatial_variation(

                rng=rng,

                random_variation=random_variation,

                horizontal_correlation_length=(
                    horizontal_correlation_length
                ),

                vertical_correlation_length=(
                    vertical_correlation_length
                )
            )
        )

        values += spatial_variation


        # ========================================================
        # 4. LOCAL THERMAL INTRUSIONS / ANOMALIES
        # ========================================================

        self.anomalies = []

        for _ in range(
            number_of_anomalies
        ):

            center_x = float(
                rng.uniform(
                    self.x_min,
                    self.x_max
                )
            )

            center_y = float(
                rng.uniform(
                    self.y_min,
                    self.y_max
                )
            )

            center_z = float(
                rng.uniform(
                    self.z_min,
                    self.z_max
                )
            )

            # Positive value:
            #     warm intrusion
            #
            # Negative value:
            #     cold intrusion

            amplitude = float(
                rng.uniform(
                    -anomaly_amplitude_max,
                    anomaly_amplitude_max
                )
            )

            sigma_x = float(
                rng.uniform(
                    anomaly_horizontal_sigma_min,
                    anomaly_horizontal_sigma_max
                )
            )

            sigma_y = float(
                rng.uniform(
                    anomaly_horizontal_sigma_min,
                    anomaly_horizontal_sigma_max
                )
            )

            sigma_z = float(
                rng.uniform(
                    anomaly_vertical_sigma_min,
                    anomaly_vertical_sigma_max
                )
            )


            thermal_anomaly = (
                generate_gaussian_blob_3d(

                    self.X,
                    self.Y,
                    self.Z,

                    center_x,
                    center_y,
                    center_z,

                    sigma_x,
                    sigma_y,
                    sigma_z,

                    amplitude
                )
            )


            values += thermal_anomaly


            self.anomalies.append(

                {
                    "center_x": center_x,

                    "center_y": center_y,

                    "center_z": center_z,

                    "depth": -center_z,

                    "amplitude": amplitude,

                    "sigma_x": sigma_x,

                    "sigma_y": sigma_y,

                    "sigma_z": sigma_z
                }
            )


        # ========================================================
        # 5. SAVE FINAL FIELD
        # ========================================================

        self.values = values

        return self.values


    # ============================================================
    # QUERY FIELD
    # ============================================================

    def query(
        self,
        x,
        y,
        z
    ):

        if self.values is None:

            raise ValueError(
                "Temperature field has not been generated or loaded."
            )

        if self.terrain_surface is not None:
            valid, _ = self.terrain_surface.is_water(x, y, z)
            if not valid:
                raise ValueError(
                    f"Position ({x}, {y}, {z}) is outside the water volume."
                )


        return trilinear_interpolate(

            self.values,

            x,
            y,
            z,

            x_min=self.x_min,
            y_min=self.y_min,
            z_min=self.z_min,

            dx=self.dx,
            dy=self.dy,
            dz=self.dz
        )


    # ============================================================
    # METADATA
    # ============================================================

    def get_metadata(self):

        metadata = (
            super().get_metadata()
        )


        metadata.update(

            {
                "master_seed":
                    self.master_seed,

                "field_seed":
                    int(self.seed),

                "units":
                    "degC",


                # -----------------------------------------------
                # Thermal-model parameters
                # -----------------------------------------------

                "surface_temperature":
                    float(
                        self.config.get(
                            "surface_temperature",
                            22.0
                        )
                    ),

                "deep_temperature":
                    float(
                        self.config.get(
                            "deep_temperature",
                            8.0
                        )
                    ),

                "thermocline_depth":
                    float(
                        self.config.get(
                            "thermocline_depth",
                            12.0
                        )
                    ),

                "thermocline_thickness":
                    float(
                        self.config.get(
                            "thermocline_thickness",
                            3.0
                        )
                    ),


                # -----------------------------------------------
                # Spatial variation
                # -----------------------------------------------

                "random_variation":
                    float(
                        self.config.get(
                            "random_variation",
                            0.3
                        )
                    ),

                "horizontal_correlation_length":
                    float(
                        self.config.get(
                            "horizontal_correlation_length",
                            8.0
                        )
                    ),

                "vertical_correlation_length":
                    float(
                        self.config.get(
                            "vertical_correlation_length",
                            2.0
                        )
                    ),


                # -----------------------------------------------
                # Result statistics
                # -----------------------------------------------

                "min_value": (

                    float(
                        np.min(
                            self.values
                        )
                    )

                    if self.values is not None

                    else None
                ),

                "max_value": (

                    float(
                        np.max(
                            self.values
                        )
                    )

                    if self.values is not None

                    else None
                ),

                "mean_value": (

                    float(
                        np.mean(
                            self.values
                        )
                    )

                    if self.values is not None

                    else None
                ),


                # -----------------------------------------------
                # Thermal anomalies
                # -----------------------------------------------

                "anomalies":
                    self.anomalies
            }
        )


        return metadata
