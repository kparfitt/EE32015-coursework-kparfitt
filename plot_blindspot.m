table_main = output_data_3;
z_vals = unique(table_main.z);
for i = 1 : 1 : length(z_vals)
    z = z_vals(i);
    z_layer = table_main(table_main.z == z, :);
    x_dat = z_layer.a .* cosd(z_layer.theta);
    y_dat = z_layer.b .* sind(z_layer.theta);
    x_dat = x_dat(z_layer.detected == 1);
    y_dat = y_dat(z_layer.detected == 1);
    figure(i);
    scatter(x_dat, y_dat);
    xlabel("x");
    ylabel("y");
    xlim([-1.5, 1.5]);
    ylim([-1.5, 1.5]);
    axis equal; 
    title(strcat("z: ", num2str(z)));
    hold on
    robot_width = 0.7;
    robot_length = 1.2;
    rectangle('Position', [-robot_width/2, -robot_length/2, robot_width, robot_length], 'EdgeColor', 'r', 'LineWidth', 2); 
    plot(NaN, NaN, 'r', 'LineWidth', 2);
    a = 0.5;
    b = 0.68;
    rectangle('Position', [-a, -b, 2*a, 2*b], 'Curvature', [1 1], 'EdgeColor', 'k', 'LineStyle', '--', 'LineWidth', 1.5);
    plot(NaN, NaN, 'k', 'LineWidth', 1.5, 'LineStyle','--');
    a2 = 1.3;
    b2 = 1.48;
    rectangle('Position', [-a2, -b2, 2*a2, 2*b2], 'Curvature', [1 1], 'EdgeColor', 'k', 'LineStyle', '--', 'LineWidth', 1.5);
    hold off
    legend("Detected obstacle", "Chassis", "Test boundaries")
end
