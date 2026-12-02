`timescale 1ns/1ps
module ekf_6dof_top (
    input  wire               clk, rst_n, in_valid, out_ready,
    output wire               in_ready,
    input  wire signed [15:0] gyro_x, gyro_y, gyro_z,
    input  wire signed [15:0] obs_roll, obs_pitch, obs_yaw, dt_q15,
    input  wire        [15:0] q_noise_q15, r_noise_q15,
    output reg                out_valid,
    output reg  signed [15:0] est_roll, est_pitch, est_yaw,
    output reg  signed [15:0] est_bias_x, est_bias_y, est_bias_z,
    output reg         [15:0] cov_p_q15
);
    localparam [1:0] S_IDLE = 2'd0, S_PREDICT = 2'd1, S_UPDATE = 2'd2, S_DONE = 2'd3;
    localparam [15:0] P_INIT = 16'h2000, P_MIN = 16'h0100;
    reg [1:0] state;
    reg signed [15:0] r_gx, r_gy, r_gz, r_or, r_op, r_oy, r_dt, pred_r, pred_p, pred_y;
    reg [15:0] r_q, r_r, p_pred_q15, k_gain_q15;
    assign in_ready = (state == S_IDLE);

    function signed [15:0] sat16;
        input signed [31:0] val;
        begin
            if (val > 32'sd32767)       sat16 = 16'sd32767;
            else if (val < -32'sd32768) sat16 = -16'sd32768;
            else                        sat16 = val[15:0];
        end
    endfunction
    wire signed [16:0] gx_c = $signed({r_gx[15], r_gx}) - $signed({est_bias_x[15], est_bias_x});
    wire signed [16:0] gy_c = $signed({r_gy[15], r_gy}) - $signed({est_bias_y[15], est_bias_y});
    wire signed [16:0] gz_c = $signed({r_gz[15], r_gz}) - $signed({est_bias_z[15], est_bias_z});
    wire signed [32:0] dx_r = gx_c * r_dt, dx_p = gy_c * r_dt, dx_y = gz_c * r_dt;
    wire signed [32:0] n_pr_w = $signed({{17{est_roll[15]}}, est_roll}) + (dx_r >>> 15);
    wire signed [31:0] n_pr = n_pr_w[31:0];
    wire signed [32:0] n_pp_w = $signed({{17{est_pitch[15]}}, est_pitch}) + (dx_p >>> 15);
    wire signed [31:0] n_pp = n_pp_w[31:0];
    wire signed [32:0] n_py_w = $signed({{17{est_yaw[15]}}, est_yaw}) + (dx_y >>> 15);
    wire signed [31:0] n_py = n_py_w[31:0];
    wire [16:0] n_p = {1'b0, cov_p_q15} + {1'b0, r_q};
    wire [15:0] n_p_clamp = (n_p > 17'd32767) ? 16'd32767 : n_p[15:0];

    wire [16:0] p_plus_r = {1'b0, p_pred_q15} + {1'b0, r_r};
    reg  [15:0] k_comb;
    always @(*) begin
        if (p_plus_r == 17'd0)                                 k_comb = 16'h4000;
        else if ({1'b0, p_pred_q15} >= p_plus_r)               k_comb = 16'h7FFF;
        else if ({2'b0, p_pred_q15, 1'b0} >= {2'b0, p_plus_r})
            k_comb = (({1'b0, p_pred_q15} + ({1'b0, p_pred_q15} >> 2)) >= p_plus_r) ? 16'h6666 : 16'h4CCC;
        else if ({3'b0, p_pred_q15, 2'b0} >= {4'b0, p_plus_r}) k_comb = 16'h2800;
        else if ({4'b0, p_pred_q15, 3'b0} >= {6'b0, p_plus_r}) k_comb = 16'h1400;
        else                                                   k_comb = 16'h0800;
    end
    wire signed [16:0] ir = $signed({r_or[15], r_or}) - $signed({pred_r[15], pred_r});
    wire signed [16:0] ip = $signed({r_op[15], r_op}) - $signed({pred_p[15], pred_p});
    wire signed [16:0] iy = $signed({r_oy[15], r_oy}) - $signed({pred_y[15], pred_y});
    wire signed [16:0] ks = $signed({1'b0, k_gain_q15});
    wire signed [33:0] cr = ir * ks, cp = ip * ks, cy = iy * ks;
    wire signed [33:0] ur_w = $signed({{18{pred_r[15]}}, pred_r}) + (cr >>> 15);
    wire signed [31:0] ur = ur_w[31:0];
    wire signed [33:0] up_w = $signed({{18{pred_p[15]}}, pred_p}) + (cp >>> 15);
    wire signed [31:0] up = up_w[31:0];
    wire signed [33:0] uy_w = $signed({{18{pred_y[15]}}, pred_y}) + (cy >>> 15);
    wire signed [31:0] uy = uy_w[31:0];
    wire signed [33:0] ubx_w = $signed({{18{est_bias_x[15]}}, est_bias_x}) - (cr >>> 19);
    wire signed [31:0] ubx = ubx_w[31:0];
    wire signed [33:0] uby_w = $signed({{18{est_bias_y[15]}}, est_bias_y}) - (cp >>> 19);
    wire signed [31:0] uby = uby_w[31:0];
    wire signed [33:0] ubz_w = $signed({{18{est_bias_z[15]}}, est_bias_z}) - (cy >>> 19);
    wire signed [31:0] ubz = ubz_w[31:0];
    wire [15:0] one_mk = 16'd32768 - k_gain_q15;
    wire [31:0] p_upd_f = p_pred_q15 * one_mk;
    wire [15:0] p_upd = (p_upd_f[30:15] < P_MIN) ? P_MIN : p_upd_f[30:15];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE; out_valid <= 0; cov_p_q15 <= P_INIT;
            est_roll <= 0; est_pitch <= 0; est_yaw <= 0;
            est_bias_x <= 0; est_bias_y <= 0; est_bias_z <= 0;
            r_gx <= 0; r_gy <= 0; r_gz <= 0; r_or <= 0; r_op <= 0; r_oy <= 0;
            r_dt <= 0; r_q <= 0; r_r <= 0; pred_r <= 0; pred_p <= 0; pred_y <= 0;
            p_pred_q15 <= 0; k_gain_q15 <= 0;
        end else case (state)
            S_IDLE: begin
                out_valid <= 0;
                if (in_valid) begin
                    r_gx <= gyro_x; r_gy <= gyro_y; r_gz <= gyro_z;
                    r_or <= obs_roll; r_op <= obs_pitch; r_oy <= obs_yaw;
                    r_dt <= dt_q15; r_q <= q_noise_q15; r_r <= r_noise_q15;
                    state <= S_PREDICT;
                end
            end
            S_PREDICT: begin
                pred_r <= sat16(n_pr); pred_p <= sat16(n_pp); pred_y <= sat16(n_py);
                p_pred_q15 <= n_p_clamp; state <= S_UPDATE;
            end
            S_UPDATE: begin k_gain_q15 <= k_comb; state <= S_DONE; end
            S_DONE: begin
                if (!out_valid) begin
                    est_roll <= sat16(ur); est_pitch <= sat16(up); est_yaw <= sat16(uy);
                    est_bias_x <= sat16(ubx); est_bias_y <= sat16(uby); est_bias_z <= sat16(ubz);
                    cov_p_q15 <= p_upd; out_valid <= 1;
                end else if (out_ready) begin out_valid <= 0; state <= S_IDLE; end
            end
        endcase
    end
endmodule
