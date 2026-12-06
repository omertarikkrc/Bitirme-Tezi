function results = rl_unscale_results(results, params)
% RL_UNSCALE_RESULTS  Sonuçları fiziksel birimlere çevirir (Python hücre 37, rl_unscale_results).
%   Kütle × m_scale, konum ve hız × r_scale, itki × (m_scale · r_scale). Açılar, q, ω, σ değişmez.
    r_scale = params.r_scale;
    m_scale = params.m_scale;

    results.x_all(1, :)   = results.x_all(1, :)   * m_scale;
    results.x_all(2:4, :) = results.x_all(2:4, :) * r_scale;
    results.x_all(5:7, :) = results.x_all(5:7, :) * r_scale;
    results.u_all(1, :)   = results.u_all(1, :)   * (m_scale * r_scale);

    results.x_nodes(1, :)   = results.x_nodes(1, :)   * m_scale;
    results.x_nodes(2:4, :) = results.x_nodes(2:4, :) * r_scale;
    results.x_nodes(5:7, :) = results.x_nodes(5:7, :) * r_scale;
    results.u_nodes(1, :)   = results.u_nodes(1, :)   * (m_scale * r_scale);
end